"""The environment a mission is flown in: air, wind and sun at a place and time.

Positions are in flightdata's frame for an `Origin` at home facing north: x east,
y north, z up (m), with heights above mean sea level. Winds are the velocity of
the air (the direction it blows towards), as ArduPilot logs them, in the same
frame.

- Air: the standard atmosphere with a temperature offset (`isa`), as a
  `geometry.Air`. Pressure is hydrostatic with the shifted temperature.
- Wind: `WindProfile`, wind against height and optionally time, tabulated and
  interpolated linearly (held constant beyond the table). `wind_model` gives a
  `flightdata.WindModel` for flightdata's `Environment`.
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

from collections.abc import Callable
from dataclasses import dataclass, field

import geometry as g
import numpy as np
import pandas as pd
from scipy.interpolate import RegularGridInterpolator

from acdesign.atmosphere import sutherland_viscosity

R = 287.058
G0 = 9.80665
ISA_T0 = 288.15
ISA_P0 = 101325.0
ISA_LAPSE = 0.0065
ISA_TROPOPAUSE = 11000.0


def isa(height, temperature_offset: float = 0.0, sea_level_pressure: float = ISA_P0) -> g.Air:
    """The standard atmosphere at geopotential heights (m, up to 20 km) with the
    temperature shifted by temperature_offset (K) at every height.

    Pressure follows from the hydrostatic equation with the shifted temperature
    and sea_level_pressure (Pa) at height 0, so on a warm day the pressure aloft
    is higher than on the standard day and the density changes less than the
    temperature alone says.
    """
    h = np.atleast_1d(np.asarray(height, float))
    if np.any(h > 20000):
        raise ValueError("isa covers heights up to 20 km")
    T0 = ISA_T0 + temperature_offset
    ht = np.minimum(h, ISA_TROPOPAUSE)
    T = T0 - ISA_LAPSE * ht
    p = sea_level_pressure * (T / T0) ** (G0 / (R * ISA_LAPSE))
    p = np.where(h > ISA_TROPOPAUSE, p * np.exp(-G0 * (h - ISA_TROPOPAUSE) / (R * T)), p)
    return g.Air.from_pt(p, T)


# --- wind ----------------------------------------------------------------------------


def wind_from(speed, direction_from) -> tuple[np.ndarray, np.ndarray]:
    """(east, north) components of a wind of speed (m/s) blowing FROM the
    compass direction direction_from (degrees), as forecasts give it."""
    d = np.radians(np.asarray(direction_from, float))
    s = np.asarray(speed, float)
    return -s * np.sin(d), -s * np.cos(d)


@dataclass
class WindProfile:
    """Wind against height (m AMSL) and optionally time (s), tabulated.

    east and north have shape (heights,) or, with times, (times, heights).
    Interpolated linearly, held at the end values outside the table.
    """

    heights: np.ndarray
    east: np.ndarray
    north: np.ndarray
    times: np.ndarray | None = None

    def __post_init__(self):
        self.heights = np.atleast_1d(np.asarray(self.heights, float))
        self.east = np.asarray(self.east, float)
        self.north = np.asarray(self.north, float)
        shape = (len(self.heights),) if self.times is None else (len(self.times), len(self.heights))
        if self.times is not None:
            self.times = np.atleast_1d(np.asarray(self.times, float))
        self.east = np.broadcast_to(self.east, shape).copy()
        self.north = np.broadcast_to(self.north, shape).copy()
        if len(self.heights) == 1:  # a uniform wind: two equal rows so the interpolators work
            self.heights = np.r_[self.heights, self.heights + 1]
            self.east = np.stack([self.east, self.east], axis=-1).reshape(*shape[:-1], 2)
            self.north = np.stack([self.north, self.north], axis=-1).reshape(*shape[:-1], 2)
        if self.times is not None and len(self.times) == 1:
            self.times = np.r_[self.times, self.times + 1]
            self.east, self.north = np.r_[self.east, self.east], np.r_[self.north, self.north]
        grid = (self.heights,) if self.times is None else (self.times, self.heights)
        kw = dict(bounds_error=False, fill_value=None)  # points are clipped to the table first
        self._e = RegularGridInterpolator(grid, self.east, **kw)
        self._n = RegularGridInterpolator(grid, self.north, **kw)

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
        """(east, north) wind (m/s) at heights (m AMSL) and times (s)."""
        h = np.clip(np.asarray(height, float), self.heights[0], self.heights[-1])
        if self.times is None:
            pts = h[..., None]
        else:
            t = np.zeros_like(h) if time is None else np.broadcast_to(np.asarray(time, float), h.shape)
            pts = np.stack([np.clip(t, self.times[0], self.times[-1]), h], axis=-1)
        return self._e(pts).reshape(h.shape), self._n(pts).reshape(h.shape)

    def wind_model(self, origin_height: float = 0.0):
        """A flightdata.WindModel of this profile, taking heights above the
        origin (as flightdata's Environment.from_flight_wmodel gives them)."""
        from flightdata import WindModel

        def func(height, time):
            e, n = self(np.asarray(height, float) + origin_height, time)
            return g.Point(e, n, np.zeros_like(e))

        return WindModel(func, "table", [self.heights, self.east, self.north, self.times])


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
        kw = dict(bounds_error=False, fill_value=None)
        self._irr = {k: RegularGridInterpolator((self.t, self.heights), v, **kw) for k, v in tables.items()}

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
        pts = np.stack([np.clip(t, self.t[0], self.t[-1]), np.clip(h, self.heights[0], self.heights[-1])], axis=-1)
        c = self.cloud_factor(t)
        return {k: np.clip(f(pts), 0, None).reshape(t.shape) * c for k, f in self._irr.items()}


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
        sun_e, sun_n, sun_u and dni, dhi, ghi (W/m^2)."""
        t, h = np.broadcast_arrays(np.asarray(t, float), np.asarray(height, float))
        a = self.air(h.ravel())
        out = dict(P=a.P.reshape(h.shape), T=a.T.reshape(h.shape), rho=a.rho.reshape(h.shape))
        out["mu"] = sutherland_viscosity(out["T"])
        out["wind_e"], out["wind_n"] = self.wind(h, t)
        if self.sun is not None:
            d = self.sun.direction(t)
            out.update(sun_e=d[..., 0], sun_n=d[..., 1], sun_u=d[..., 2], **self.sun.irradiance(t, h))
        return out

    def environment(self, t, height):
        """A flightdata.Environment at times t (s) and heights (m AMSL)."""
        from flightdata import Environment

        t = np.asarray(t, float)
        e = self.at(t, height)
        return Environment(
            g.Time.from_t(t), g.Air(e["P"], e["T"], e["rho"]), g.Point(e["wind_e"], e["wind_n"], np.zeros_like(t))
        )
