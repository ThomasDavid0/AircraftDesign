"""The environment a mission is flown in: air, wind and sun at a place and time.

Positions are in flightdata's frame for an `Origin` at home facing north: x east,
y north, z up (m), with heights above mean sea level. Winds are the velocity of
the air (the direction it blows towards), as ArduPilot logs them, in the same
frame.

- Air: the standard atmosphere with a temperature offset (`isa`, geometry's
  `Air.isa`). Pressure is hydrostatic with the shifted temperature.
- Wind: `WindProfile`, wind against height and optionally time, a flightdata
  `WindModel.table` (interpolated linearly, held constant beyond the table)
  with constructors for forecast-style winds and a log's EKF wind.
- Sun: `Sun`, the sun's position from pvlib and the clear-sky irradiance from
  pvlib's Ineichen-Perez model with the Linke turbidity of the site, at the
  aircraft's height, times a cloud factor. The cloud factor is the fraction of
  the clear-sky irradiance that gets through, applied to the direct and diffuse
  parts alike; forecasts will set it against time (phase 5).

`MissionEnvironment` puts them together for a site and a start time, and gives a
`flightdata.Environment` along a trajectory so that a simulated flight compares
directly with a log.

Ineichen's altitude correction takes the Linke turbidity of the site's ground,
so at 4-6 km above a low site it overestimates the diffuse light somewhat. The
irradiance is checked against measured solar power in the MACE0 replay.
"""

import math
from bisect import bisect_right
from collections.abc import Callable
from dataclasses import dataclass, field

import geometry as g
import numpy as np
import pandas as pd

from acdesign.atmosphere import sutherland_viscosity

ISA_P0 = 101325.0


def isa(height, temperature_offset: float = 0.0, sea_level_pressure: float = ISA_P0) -> g.Air:
    """The standard atmosphere at geopotential heights (m, up to 20 km) with the
    temperature shifted by temperature_offset (K) at every height: geometry's
    `Air.isa`. Pressure is hydrostatic with the shifted temperature from
    sea_level_pressure (Pa), so on a warm day the pressure aloft is higher than
    on the standard day."""
    return g.Air.isa(height, temperature_offset, sea_level_pressure)


# --- wind ----------------------------------------------------------------------------


def wind_from(speed, direction_from) -> tuple[np.ndarray, np.ndarray]:
    """(east, north) components of a wind of speed (m/s) blowing FROM the
    compass direction direction_from (degrees), as forecasts give it."""
    d = np.radians(np.asarray(direction_from, float))
    s = np.asarray(speed, float)
    return -s * np.sin(d), -s * np.cos(d)


@dataclass
class WindProfile:
    """Wind against height (m AMSL) and optionally time (s), tabulated: a
    flightdata `WindModel.table` with constructors for forecasts and logs.

    east and north have shape (heights,) or, with times, (times, heights).
    Interpolated linearly, held at the end values outside the table.
    """

    heights: np.ndarray
    east: np.ndarray
    north: np.ndarray
    times: np.ndarray | None = None

    def __post_init__(self):
        from flightdata import WindModel

        self.heights = np.atleast_1d(np.asarray(self.heights, float))
        if self.times is not None:
            self.times = np.atleast_1d(np.asarray(self.times, float))
        shape = (len(self.heights),) if self.times is None else (len(self.times), len(self.heights))
        self.east = np.broadcast_to(np.asarray(self.east, float), shape).copy()
        self.north = np.broadcast_to(np.asarray(self.north, float), shape).copy()
        wind = np.stack([self.east, self.north, np.zeros(shape)], axis=-1)
        self.model = WindModel.table(self.heights, wind, self.times)
        self._h = self.heights.tolist()
        self._t = None if self.times is None or len(self.times) == 1 else self.times.tolist()
        self._e, self._n = np.atleast_2d(self.east).tolist(), np.atleast_2d(self.north).tolist()

    def scalar(self, height: float, time: float = 0.0) -> tuple[float, float]:
        """(east, north) at one height and time, as __call__ gives it, in plain
        Python: the simulator's every step."""
        i, fy = _frac1(self._h, height)
        if self._t is None:
            e, n = self._e[0], self._n[0]
            if fy is None:
                return e[i], n[i]
            return e[i] + (e[i + 1] - e[i]) * fy, n[i] + (n[i + 1] - n[i]) * fy
        k, fx = _frac1(self._t, time)
        out = []
        for tab in (self._e, self._n):
            v = _lerp(tab[k], i, fy)
            out.append(v if fx is None else v + (_lerp(tab[k + 1], i, fy) - v) * fx)
        return out[0], out[1]

    def __getstate__(self):  # the flightdata WindModel holds a closure: rebuilt on unpickling
        return {k: v for k, v in self.__dict__.items() if k != "model"}

    def __setstate__(self, state):
        self.__dict__.update(state)
        self.__post_init__()

    @staticmethod
    def calm() -> "WindProfile":
        return WindProfile([0.0], 0.0, 0.0)

    @staticmethod
    def uniform(speed: float, direction_from: float) -> "WindProfile":
        e, n = wind_from(speed, direction_from)
        return WindProfile([0.0], e, n)

    @staticmethod
    def from_speeds(heights, speeds, directions_from, times=None) -> "WindProfile":
        """From speeds (m/s) and the directions they blow from (degrees), as
        forecasts give them, against height and optionally time."""
        e, n = wind_from(speeds, directions_from)
        return WindProfile(heights, e, n, times)

    @staticmethod
    def from_state(state: pd.DataFrame, bin_height: float = 100.0, min_samples: int = 50) -> "WindProfile":
        """The EKF wind of a flight_state, averaged in height bands: the wind a
        logged flight was flown in, for replaying or re-simulating it."""
        d = state.dropna(subset=["alt", "wind_n", "wind_e"])
        if len(d) < min_samples:
            raise ValueError(f"{len(d)} samples with an EKF wind, need {min_samples}")
        band = np.floor(d.alt / bin_height)
        gr = d.groupby(band)
        n = gr.size()
        means = gr[["alt", "wind_e", "wind_n"]].mean()[n >= min_samples]
        if len(means) == 0:
            means = d[["alt", "wind_e", "wind_n"]].mean().to_frame().T
        return WindProfile(means.alt.to_numpy(), means.wind_e.to_numpy(), means.wind_n.to_numpy())

    def __call__(self, height, time=None) -> tuple[np.ndarray, np.ndarray]:
        """(east, north) wind (m/s) at heights (m AMSL) and times (s).

        The same interpolation as the flightdata WindModel (`self.model`), done
        on the table directly: the simulator calls this every step, and going
        through geometry Points costs about ten times as much."""
        h = np.asarray(height, float)
        if self.times is None or len(self.times) == 1:
            e, n = (self.east, self.north) if self.times is None else (self.east[0], self.north[0])
            return np.interp(h, self.heights, e), np.interp(h, self.heights, n)
        t = np.zeros_like(h) if time is None else np.broadcast_to(np.asarray(time, float), h.shape)
        return _bilinear(self.times, self.heights, np.stack([self.east, self.north], axis=-1), t, h)

    def wind_model(self, origin_height: float = 0.0):
        """A flightdata.WindModel of this profile, taking heights above the
        origin (as flightdata's Environment.from_flight_wmodel gives them)."""
        from flightdata import WindModel

        if origin_height == 0:
            return self.model
        wind = np.stack([self.east, self.north, np.zeros_like(self.east)], axis=-1)
        return WindModel.table(self.heights - origin_height, wind, self.times)


def _lerp(row: list, i: int, f: float | None) -> float:
    return row[i] if f is None else row[i] + (row[i + 1] - row[i]) * f


def _frac1(grid: list, v: float) -> tuple[int, float | None]:
    """(index, fraction to the next point) of v on a sorted grid, held at the
    ends (fraction None: exactly the point)."""
    if v <= grid[0] or len(grid) == 1:
        return 0, None
    if v >= grid[-1]:
        return len(grid) - 1, None
    i = bisect_right(grid, v) - 1
    return i, (v - grid[i]) / (grid[i + 1] - grid[i])


def _bilinear(x: np.ndarray, y: np.ndarray, table: np.ndarray, xi, yi) -> tuple[np.ndarray, ...]:
    """Linear interpolation of table (len(x), len(y), k) at (xi, yi), held at
    the edges; one array of xi's shape per k."""
    xi, yi = np.broadcast_arrays(np.asarray(xi, float), np.asarray(yi, float))

    def frac(v, grid):
        if len(grid) == 1:
            return np.zeros(v.shape, int), np.zeros(v.shape)
        v = np.clip(v, grid[0], grid[-1])
        i = np.clip(np.searchsorted(grid, v, side="right") - 1, 0, len(grid) - 2)
        return i, (v - grid[i]) / (grid[i + 1] - grid[i])

    i, fx = frac(xi, x)
    j, fy = frac(yi, y)
    i1 = np.minimum(i + 1, len(x) - 1)
    j1 = np.minimum(j + 1, len(y) - 1)
    fx, fy = fx[..., None], fy[..., None]
    v = (table[i, j] * (1 - fx) * (1 - fy) + table[i1, j] * fx * (1 - fy) + table[i, j1] * (1 - fx) * fy
         + table[i1, j1] * fx * fy)  # fmt: skip
    return tuple(v[..., k] for k in range(table.shape[-1]))


# --- sun -----------------------------------------------------------------------------


def _pvlib():
    try:
        import pvlib
    except ImportError as e:  # pragma: no cover
        raise ImportError("the sun needs pvlib: install acdesign[mission]") from e
    return pvlib


@dataclass
class Site:
    """A place: latitude and longitude (degrees), ground height (m AMSL) and its
    time zone (an IANA name, for reading local times)."""

    lat: float
    lon: float
    alt: float = 0.0
    tz: str = "UTC"
    name: str = ""

    @property
    def gps(self) -> g.GPS:
        return g.GPS(self.lat, self.lon, self.alt)

    def time(self, local: str) -> pd.Timestamp:
        """A local time string at this site as a timestamp."""
        t = pd.Timestamp(local)
        return t.tz_localize(self.tz) if t.tzinfo is None else t


@dataclass
class Sun:
    """Sun position and clear-sky irradiance at a site over a time window,
    tabulated against time and height so the simulator can look it up quickly.

    cloud is the fraction of the clear-sky irradiance that gets through: a
    number, or a function of the time in seconds from `start`. albedo is the
    ground's, for the light reflected onto tilted cells.
    """

    site: Site
    start: pd.Timestamp
    duration: float  # s
    cloud: float | Callable = 1.0
    albedo: float = 0.2
    dt: float = 60.0  # s between table times
    heights: np.ndarray = field(default_factory=lambda: np.arange(0.0, 12001.0, 500.0))

    def __post_init__(self):
        pvlib = _pvlib()
        self.start = pd.Timestamp(self.start)
        if self.start.tzinfo is None:
            self.start = self.start.tz_localize(self.site.tz)
        self.t = np.arange(0.0, self.duration + self.dt, self.dt)
        times = self.start + pd.to_timedelta(self.t, unit="s")
        pos = pvlib.solarposition.get_solarposition(times, self.site.lat, self.site.lon, self.site.alt)
        self.zenith = pos.apparent_zenith.to_numpy()
        self.azimuth = np.unwrap(np.radians(pos.azimuth.to_numpy()))
        linke = pvlib.clearsky.lookup_linke_turbidity(times, self.site.lat, self.site.lon).to_numpy()
        dni_extra = pvlib.irradiance.get_extra_radiation(times).to_numpy()
        am_rel = pvlib.atmosphere.get_relative_airmass(self.zenith)
        tables = {k: np.zeros((len(self.t), len(self.heights))) for k in ("ghi", "dni", "dhi")}
        with np.errstate(divide="ignore", invalid="ignore"):  # the sun below the horizon
            self._clearsky(pvlib, am_rel, linke, dni_extra, tables)
        self._keys = ("ghi", "dni", "dhi")
        self._table = np.clip(np.stack([tables[k] for k in self._keys], axis=-1), 0, None)
        self._tl, self._hl = self.t.tolist(), np.asarray(self.heights, float).tolist()
        self._zl, self._al = self.zenith.tolist(), self.azimuth.tolist()
        self._tab = self._table.tolist()

    def scalar(self, t: float, height: float) -> tuple[float, ...]:
        """(sun_e, sun_n, sun_u, ghi, dni, dhi) at one time and height, as
        direction() and irradiance() give them, in plain Python."""
        k, fx = _frac1(self._tl, t)
        z = self._zl[k] if fx is None else self._zl[k] + (self._zl[k + 1] - self._zl[k]) * fx
        a = self._al[k] if fx is None else self._al[k] + (self._al[k + 1] - self._al[k]) * fx
        z, a = math.radians(z), a % (2 * math.pi)
        i, fy = _frac1(self._hl, height)
        c = float(self.cloud_factor(t)) if callable(self.cloud) else float(self.cloud)

        def cell(r, j):
            row = self._tab[r]
            return row[i][j] if fy is None else row[i][j] + (row[i + 1][j] - row[i][j]) * fy

        irr = []
        for j in range(3):
            v = cell(k, j)
            irr.append((v if fx is None else v + (cell(k + 1, j) - v) * fx) * c)
        sz = math.sin(z)
        return sz * math.sin(a), sz * math.cos(a), math.cos(z), irr[0], irr[1], irr[2]

    def _clearsky(self, pvlib, am_rel, linke, dni_extra, tables):
        for j, h in enumerate(self.heights):
            am = pvlib.atmosphere.get_absolute_airmass(am_rel, pvlib.atmosphere.alt2pres(h))
            cs = pvlib.clearsky.ineichen(self.zenith, am, linke, altitude=h, dni_extra=dni_extra)
            for k in tables:
                tables[k][:, j] = np.nan_to_num(np.asarray(cs[k], float))

    def position(self, t) -> tuple[np.ndarray, np.ndarray]:
        """Apparent zenith and azimuth (radians, azimuth clockwise from north)
        at times t (s from start)."""
        t = np.asarray(t, float)
        return np.radians(np.interp(t, self.t, self.zenith)), np.mod(np.interp(t, self.t, self.azimuth), 2 * np.pi)

    def direction(self, t) -> np.ndarray:
        """Unit vector towards the sun, (..., 3) as (east, north, up)."""
        z, a = self.position(t)
        return np.stack([np.sin(z) * np.sin(a), np.sin(z) * np.cos(a), np.cos(z)], axis=-1)

    def cloud_factor(self, t) -> np.ndarray:
        t = np.asarray(t, float)
        return np.asarray(self.cloud(t), float) if callable(self.cloud) else np.full_like(t, self.cloud)

    def irradiance(self, t, height) -> dict[str, np.ndarray]:
        """Direct normal, diffuse horizontal and global horizontal irradiance
        (W/m^2) at times t (s from start) and heights (m AMSL), with the cloud
        factor applied; zero at night."""
        t, h = np.broadcast_arrays(np.asarray(t, float), np.asarray(height, float))
        c = self.cloud_factor(t)
        vals = _bilinear(self.t, self.heights, self._table, t, h)
        return {k: v * c for k, v in zip(self._keys, vals)}


# --- together ------------------------------------------------------------------------


@dataclass
class MissionEnvironment:
    """Air, wind and sun for a mission at a site starting at a time.

    Times are seconds from `start`; heights are m AMSL. The sun is tabulated
    over `duration` seconds (None: no sun, e.g. at night or for a check that
    leaves solar power out).
    """

    site: Site
    start: pd.Timestamp
    duration: float = 6 * 3600.0
    temperature_offset: float = 0.0
    sea_level_pressure: float = ISA_P0
    wind: WindProfile = field(default_factory=WindProfile.calm)
    cloud: float | Callable = 1.0
    albedo: float = 0.2
    sun: Sun | None = None
    solar: bool = True

    def __post_init__(self):
        self.start = pd.Timestamp(self.start)
        if self.start.tzinfo is None:
            self.start = self.start.tz_localize(self.site.tz)
        if self.solar and self.sun is None:
            self.sun = Sun(self.site, self.start, self.duration, self.cloud, self.albedo)

    @property
    def origin(self):
        """flightdata Origin at the site facing north: x east, y north, z up."""
        from flightdata import Origin

        return Origin(self.site.name or "home", self.site.gps, 0.0)

    def air(self, height) -> g.Air:
        return isa(height, self.temperature_offset, self.sea_level_pressure)

    def at(self, t, height) -> dict[str, np.ndarray]:
        """Everything at times t (s) and heights (m AMSL), as arrays: P (Pa), T
        (K), rho, mu, wind_e, wind_n (m/s), and with the sun its direction
        sun_e, sun_n, sun_u and dni, dhi, ghi (W/m^2). For one time and height
        (the simulator's every step) the values are plain floats."""
        if np.ndim(t) == 0 and np.ndim(height) == 0:
            return self._at_scalar(float(t), float(height))
        t, h = np.broadcast_arrays(np.asarray(t, float), np.asarray(height, float))
        a = self.air(h.ravel())
        out = dict(P=a.P.reshape(h.shape), T=a.T.reshape(h.shape), rho=a.rho.reshape(h.shape))
        out["mu"] = sutherland_viscosity(out["T"])
        out["wind_e"], out["wind_n"] = self.wind(h, t)
        if self.sun is not None:
            d = self.sun.direction(t)
            out.update(sun_e=d[..., 0], sun_n=d[..., 1], sun_u=d[..., 2], **self.sun.irradiance(t, h))
        return out

    def _at_scalar(self, t: float, h: float) -> dict[str, float]:
        from geometry.air import G0, ISA_LAPSE, ISA_T0, ISA_TROPOPAUSE, R

        if h > 20000:
            raise ValueError("Air.isa covers heights up to 20 km")
        T0 = ISA_T0 + self.temperature_offset
        T = T0 - ISA_LAPSE * min(h, ISA_TROPOPAUSE)
        P = self.sea_level_pressure * (T / T0) ** (G0 / (R * ISA_LAPSE))
        if h > ISA_TROPOPAUSE:
            P *= math.exp(-G0 * (h - ISA_TROPOPAUSE) / (R * T))
        out = dict(P=P, T=T, rho=P / (R * T), mu=1.716e-5 * (T / 273.15) ** 1.5 * (273.15 + 110.4) / (T + 110.4))
        out["wind_e"], out["wind_n"] = self.wind.scalar(h, t)
        if self.sun is not None:
            out["sun_e"], out["sun_n"], out["sun_u"], out["ghi"], out["dni"], out["dhi"] = self.sun.scalar(t, h)
        return out

    def environment(self, t, height):
        """A flightdata.Environment at times t (s) and heights (m AMSL)."""
        from flightdata import Environment

        t = np.asarray(t, float)
        e = self.at(t, height)
        return Environment(
            g.Time.from_t(t), g.Air(e["P"], e["T"], e["rho"]), g.Point(e["wind_e"], e["wind_n"], np.zeros_like(t))
        )
