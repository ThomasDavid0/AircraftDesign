"""Weather forecasts for a site and time window, from Open-Meteo, into a
`MissionEnvironment`.

Open-Meteo (open-meteo.com, no key; data CC BY 4.0) gives, hourly:

- on pressure levels (`levels_for` the site: from the ground to about 3.6 km
  above it; 600 to 400 hPa, 4.4 to 7.6 km, at the 4000 m stand-in site): wind speed and direction,
  temperature and geopotential height;
- at the surface: temperature at 2 m, wind at 10 m, cloud cover (total, low,
  mid, high) and the global horizontal irradiance (shortwave_radiation, the
  mean over the hour before the time stamp).

Three kinds of forecast, all held the same way (`Forecast`, with a member axis):

- "forecast": the deterministic forecast (api.open-meteo.com), one member, up
  to 16 days ahead;
- "ensemble": an ensemble (ensemble-api.open-meteo.com; ECMWF IFS 0.25 by
  default, 51 members, 15 days ahead), for the forecast's spread;
- "analogue": past days from the historical forecast archive
  (historical-forecast-api.open-meteo.com) put onto the planned day, one member
  per day: the spread of the weather at that time of year, for planning further
  ahead than a forecast reaches.

Each download is cached to a JSON file (the API's own response with what was
asked and when it was fetched), in ACDESIGN_CACHE/forecasts (default
~/.cache/acdesign/forecasts) or a folder of your choice, so the field laptop
works with no internet: `get_forecast` uses a cached file that covers the
window when the download fails or when it is new enough, and logs how old the
forecast is whenever it is used (`Forecast.age`, `Forecast.describe`).

Into the environment (`Forecast.environment`):

- wind: a `WindProfile` against height (the levels' mean geopotential heights
  above the ground, and 10 m above the ground) and time;
- air: the temperature offset from the ISA and the sea-level pressure that put
  the ISA through the levels' temperature and pressure at their heights (least
  squares over the window), so density at altitude follows the forecast;
- sun: the cloud factor against time, the forecast's irradiance over pvlib's
  clear-sky irradiance at the ground (the clear-sky index), held where the sun
  is low. It is the ground's: an aircraft above low cloud gets more.

`member` picks one member, or "median": the median wind speed, temperature,
height and cloud factor across members with the mean wind direction (as a
vector). The model's own ends (low, likely, high) are separate from the
forecast's spread; `members()` gives each member's environment for a Monte
Carlo (monte_carlo.py).
"""

from __future__ import annotations

import json
import os
import time
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import pandas as pd
from loguru import logger

from .environment import ISA_P0, MissionEnvironment, Site, Sun, WindProfile, isa, wind_from

ALL_LEVELS = (1000, 975, 950, 925, 900, 850, 800, 750, 700, 650, 600, 550, 500, 450, 400, 350, 300)  # hPa
LEVELS = (600, 550, 500, 450, 400)  # hPa: the 4000 m stand-in site's (levels_for)
LEVEL_VARS = ("wind_speed", "wind_direction", "temperature", "geopotential_height")
SURFACE_VARS = ("temperature_2m", "wind_speed_10m", "wind_direction_10m", "cloud_cover", "cloud_cover_low",
                "cloud_cover_mid", "cloud_cover_high", "shortwave_radiation")  # fmt: skip
ENSEMBLE_SURFACE_VARS = ("temperature_2m", "wind_speed_10m", "wind_direction_10m", "cloud_cover", "shortwave_radiation")
URLS = dict(
    forecast="https://api.open-meteo.com/v1/forecast",
    ensemble="https://ensemble-api.open-meteo.com/v1/ensemble",
    historical="https://historical-forecast-api.open-meteo.com/v1/forecast",
)
USER_AGENT = "acdesign mission planner"
CLEAR_MIN = 100.0  # W/m^2: below this clear-sky irradiance the cloud factor is held from the nearest hour
CLOUD_MAX = 1.1  # the clear-sky index is capped here (cloud edges, and the model's clear sky against pvlib's)


def levels_for(site: Site, depth: float = 3600.0) -> tuple[int, ...]:
    """The pressure levels (hPa) from the ground up to about `depth` m above it
    in the standard atmosphere: 600-400 hPa at 4000 m, 800-550 hPa at 1800 m.
    A model without some of them (the ECMWF ensemble has 600, 500 and 400 of
    these) leaves them out."""
    top, ground = isa(site.alt + depth).P[0] / 100, isa(site.alt).P[0] / 100
    return tuple(p for p in ALL_LEVELS if top <= p <= ground)


def cache_dir() -> Path:
    return Path(os.environ.get("ACDESIGN_CACHE", Path.home() / ".cache" / "acdesign")) / "forecasts"


# --- downloading and caching ----------------------------------------------------------


def _get(url: str, params: dict, timeout: float = 30.0, retries: int = 2) -> dict:
    q = urllib.parse.urlencode(params, safe=",")
    req = urllib.request.Request(f"{url}?{q}", headers={"User-Agent": USER_AGENT})
    for i in range(retries + 1):
        try:
            with urllib.request.urlopen(req, timeout=timeout) as r:
                return json.loads(r.read().decode())
        except urllib.error.HTTPError as e:  # the API says why
            reason = e.read().decode(errors="replace")
            if e.code != 429 and e.code < 500:
                raise RuntimeError(f"Open-Meteo refused the request ({e.code}): {reason}") from e
            if i == retries:  # busy or down: a failed download, so a cached forecast will do
                raise ConnectionError(f"Open-Meteo is not answering ({e.code}): {reason}") from e
            time.sleep(2.0 * (i + 1))
        except (urllib.error.URLError, TimeoutError, OSError):
            if i == retries:
                raise
            time.sleep(2.0 * (i + 1))
    raise AssertionError  # pragma: no cover


def _hourly_names(levels, surface) -> list[str]:
    return [f"{v}_{p}hPa" for p in levels for v in LEVEL_VARS] + list(surface)


def _request(kind: str, site: Site, start: pd.Timestamp, end: pd.Timestamp, model: str | None, levels) -> dict:
    surface = ENSEMBLE_SURFACE_VARS if kind == "ensemble" else SURFACE_VARS
    p = dict(latitude=f"{site.lat:.4f}", longitude=f"{site.lon:.4f}", elevation=f"{site.alt:.0f}",
             hourly=",".join(_hourly_names(levels, surface)), wind_speed_unit="ms", timezone="UTC",
             start_date=f"{start:%Y-%m-%d}", end_date=f"{end.ceil('h'):%Y-%m-%d}")  # fmt: skip
    if model:
        p["models"] = model
    return p


@dataclass
class _Cached:
    path: Path
    meta: dict

    @property
    def fetched(self) -> pd.Timestamp:
        return pd.Timestamp(self.meta["fetched"])


def _cache_name(kind: str, site: Site, start, end, model, fetched: pd.Timestamp) -> str:
    return (f"{kind}_{model or 'best'}_{site.lat:.3f}_{site.lon:.3f}_{start:%Y%m%d}_{end:%Y%m%d}_"
            f"{fetched:%Y%m%dT%H%M%S}.json")  # fmt: skip


def _cached(folder: Path, kind: str, site: Site, start: pd.Timestamp, end: pd.Timestamp, model) -> list[_Cached]:
    """Cached downloads of this kind, site and model that cover [start, end],
    newest first."""
    out = []
    for p in folder.glob(f"{kind}_{model or 'best'}_*.json"):
        try:
            meta = json.loads(p.read_text(encoding="utf-8"))["acdesign"]
        except (OSError, ValueError, KeyError):
            continue
        same_site = abs(meta["lat"] - site.lat) < 1e-3 and abs(meta["lon"] - site.lon) < 1e-3
        if same_site and pd.Timestamp(meta["start"]) <= start and pd.Timestamp(meta["end"]) >= end:
            out.append(_Cached(p, meta))
    return sorted(out, key=lambda c: c.fetched, reverse=True)


def _utc(t) -> pd.Timestamp:
    t = pd.Timestamp(t)
    return t.tz_localize("UTC") if t.tzinfo is None else t.tz_convert("UTC")


def get_forecast(
    site: Site,
    start,
    end,
    kind: str = "forecast",
    model: str | None = None,
    levels=None,
    folder: Path | str | None = None,
    max_age: float = 3 * 3600.0,
    offline: bool = False,
    ahead: float = 0.0,
) -> Forecast:
    """The forecast of `kind` ("forecast", "ensemble" or "historical") for the
    site over [start, end] (times, UTC unless they carry a zone).

    A cached download covering the window is used if it is less than max_age
    seconds old (any age for "historical", which does not change), or offline,
    or when the download fails; otherwise it is downloaded and cached. How old
    the forecast is gets logged either way. A download goes `ahead` seconds past
    `end`, so that its cached copy also covers a later window (a forecast
    fetched the day before, used at the field with no internet).
    """
    if kind not in URLS:
        raise ValueError(f"kind is one of {', '.join(URLS)}, not {kind}")
    if kind == "ensemble" and model is None:
        model = "ecmwf_ifs025"
    levels = tuple(levels or levels_for(site))
    start, end = _utc(start), _utc(end)
    folder = Path(folder) if folder is not None else cache_dir()
    folder.mkdir(parents=True, exist_ok=True)
    cached = _cached(folder, kind, site, start, end, model)
    now = pd.Timestamp.now(tz="UTC")
    fresh = [c for c in cached if kind == "historical" or (now - c.fetched).total_seconds() < max_age]
    if fresh or (offline and cached):
        return Forecast.load(fresh[0].path if fresh else cached[0].path, site)
    if offline:
        raise FileNotFoundError(f"no cached {kind} forecast in {folder} covers {start} to {end} at {site.lat}, {site.lon}")
    params = _request(kind, site, start, end + pd.Timedelta(seconds=ahead), model, levels)
    try:
        raw = _get(URLS[kind], params)
    except (urllib.error.URLError, TimeoutError, OSError) as e:
        if cached:
            logger.warning(f"forecast download failed ({e}); using the cached one")
            return Forecast.load(cached[0].path, site)
        raise ConnectionError(f"forecast download failed ({e}) and no cached {kind} forecast covers the window") from e
    hours = pd.to_datetime(raw["hourly"]["time"])  # whole days, UTC: what is covered
    raw["acdesign"] = dict(kind=kind, model=model, lat=site.lat, lon=site.lon, alt=site.alt,
                           start=str(hours[0].tz_localize("UTC")), end=str(hours[-1].tz_localize("UTC")),
                           levels=list(levels), fetched=str(now), url=URLS[kind], params=params)  # fmt: skip
    path = folder / _cache_name(kind, site, start, end, model, now)
    path.write_text(json.dumps(raw), encoding="utf-8")
    logger.info(f"{kind} forecast saved to {path}")
    return Forecast.load(path, site)


# --- the forecast ----------------------------------------------------------------------


def _member_suffixes(hourly: dict, name: str) -> list[str]:
    sfx = [""] + sorted(k[len(name):] for k in hourly if k.startswith(name + "_member"))
    return sfx


@dataclass
class Forecast:
    """Hourly forecast fields with a member axis (one member for a
    deterministic forecast). Level fields are (members, times, levels), surface
    fields (members, times). Temperatures in K, winds in m/s (speed and the
    direction it blows FROM, degrees), cloud cover 0-1, irradiance W/m^2 (mean
    over the hour before the time)."""

    site: Site
    times: pd.DatetimeIndex  # UTC
    levels: np.ndarray  # hPa
    height: np.ndarray  # geopotential height, m
    wind_speed: np.ndarray
    wind_direction: np.ndarray
    temperature: np.ndarray
    surface: dict[str, np.ndarray]
    meta: dict = field(default_factory=dict)
    cloud_override: np.ndarray | None = None  # (members, times), the median member's

    # --- reading ---

    @staticmethod
    def from_response(raw: dict, site: Site) -> Forecast:
        h = raw["hourly"]
        times = pd.DatetimeIndex(pd.to_datetime(h["time"])).tz_localize("UTC")
        meta = dict(raw.get("acdesign", {}))
        meta.update(grid_lat=raw.get("latitude"), grid_lon=raw.get("longitude"), grid_elevation=raw.get("elevation"))
        sfx = _member_suffixes(h, "temperature_2m")

        def arr(name):
            cols = [h.get(name + s) for s in sfx]
            if all(c is None for c in cols):
                return None
            n = len(times)
            return np.array([[np.nan] * n if c is None else [np.nan if v is None else v for v in c] for c in cols], float)

        levels, fields = [], {v: [] for v in LEVEL_VARS}
        for p in meta.get("levels", LEVELS):
            vals = {v: arr(f"{v}_{p}hPa") for v in LEVEL_VARS}
            if any(a is None or np.isnan(a).all() for a in vals.values()):
                continue  # not in this model
            levels.append(p)
            for v in LEVEL_VARS:
                fields[v].append(vals[v])
        if not levels:
            raise ValueError("the forecast has no pressure-level fields")
        stack = {v: _fill(np.stack(fields[v], axis=-1)) for v in LEVEL_VARS}
        surface = {}
        for v in SURFACE_VARS:
            a = arr(v)
            if a is not None and not np.isnan(a).all():
                surface[v] = _fill(a[..., None])[..., 0]
        for v in ("temperature_2m",):
            if v in surface:
                surface[v] = surface[v] + 273.15
        for v in [k for k in surface if k.startswith("cloud_cover")]:
            surface[v] = surface[v] / 100
        return Forecast(site, times, np.array(levels, float), stack["geopotential_height"], stack["wind_speed"],
                        stack["wind_direction"], stack["temperature"] + 273.15, surface, meta)  # fmt: skip

    @staticmethod
    def load(path: Path | str, site: Site | None = None) -> Forecast:
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        m = raw.get("acdesign", {})
        if site is None:
            site = Site(m["lat"], m["lon"], m.get("alt", 0.0))
        f = Forecast.from_response(raw, site)
        f.meta["path"] = str(path)
        logger.info(f.describe())
        return f

    # --- what it is ---

    @property
    def members(self) -> int:
        return self.height.shape[0]

    @property
    def fetched(self) -> pd.Timestamp | None:
        return pd.Timestamp(self.meta["fetched"]) if "fetched" in self.meta else None

    def age(self, now=None) -> float:
        """Seconds since the forecast was downloaded."""
        if self.fetched is None:
            return np.nan
        now = pd.Timestamp.now(tz="UTC") if now is None else _utc(now)
        return float((now - self.fetched).total_seconds())

    def describe(self, now=None) -> str:
        kind, model = self.meta.get("kind", "?"), self.meta.get("model") or "best match"
        span = f"{self.times[0]:%Y-%m-%d %H:%M} to {self.times[-1]:%Y-%m-%d %H:%M} UTC"
        what = f"{kind} ({model}, {self.members} member{'s' if self.members > 1 else ''}) for {span}"
        if kind in ("historical", "analogue"):
            return f"{what}: past weather from the archive, fetched {self.fetched:%Y-%m-%d %H:%M} UTC"
        a = self.age(now)
        old = f"{a / 3600:.1f} h" if a < 2 * 86400 else f"{a / 86400:.1f} days"
        return f"{what}: fetched {self.fetched:%Y-%m-%d %H:%M} UTC, {old} old"

    # --- members ---

    def member(self, m: int | str) -> Forecast:
        """One member (an index), or "median" (see the module docstring)."""
        if "shortwave_radiation" in self.surface and "clear_ratio" not in self.meta:  # the whole forecast's
            self.meta["clear_ratio"] = self.clear_ratio()
        if m == "median":
            e, n = wind_from(self.wind_speed, self.wind_direction)
            direction = np.degrees(np.arctan2(-e.mean(0), -n.mean(0))) % 360
            se, sn = wind_from(self.surface.get("wind_speed_10m", np.zeros(self.height.shape[:2])),
                               self.surface.get("wind_direction_10m", np.zeros(self.height.shape[:2])))  # fmt: skip
            surf = {k: np.median(v, axis=0)[None] for k, v in self.surface.items()}
            if "wind_direction_10m" in surf:
                surf["wind_direction_10m"] = (np.degrees(np.arctan2(-se.mean(0), -sn.mean(0))) % 360)[None]
            return Forecast(self.site, self.times, self.levels, np.median(self.height, 0)[None],
                            np.median(self.wind_speed, 0)[None], direction[None], np.median(self.temperature, 0)[None],
                            surf, dict(self.meta, member="median"), np.median(self.cloud_index(), axis=0)[None])  # fmt: skip
        i = int(m)
        return Forecast(self.site, self.times, self.levels, self.height[i : i + 1], self.wind_speed[i : i + 1],
                        self.wind_direction[i : i + 1], self.temperature[i : i + 1],
                        {k: v[i : i + 1] for k, v in self.surface.items()}, dict(self.meta, member=i),
                        None if self.cloud_override is None else self.cloud_override[i : i + 1])  # fmt: skip

    # --- into the environment ---

    def clear_sky(self) -> np.ndarray:
        """pvlib's clear-sky global horizontal irradiance at the ground (site.alt),
        as the mean over the hour before each time (as Open-Meteo's)."""
        key = ("clear_sky", str(self.times[0]), len(self.times))
        if self.meta.get("_clear_key") == key:  # members share it
            return self.meta["_clear_sky"]
        from .environment import _pvlib

        pvlib = _pvlib()
        sub = pd.date_range(self.times[0] - pd.Timedelta(minutes=55), self.times[-1], freq="5min")
        loc = pvlib.location.Location(self.site.lat, self.site.lon, altitude=self.site.alt)
        ghi = loc.get_clearsky(sub, model="ineichen").ghi.to_numpy()
        t_sub = (sub - self.times[0]).total_seconds().to_numpy()
        t = (self.times - self.times[0]).total_seconds().to_numpy()
        cum = np.r_[0, np.cumsum((ghi[1:] + ghi[:-1]) / 2 * np.diff(t_sub))]
        hi = np.interp(t, t_sub, cum)
        lo = np.interp(t - 3600, t_sub, cum)
        self.meta["_clear_key"], self.meta["_clear_sky"] = key, (hi - lo) / 3600
        return self.meta["_clear_sky"]

    def clear_ratio(self) -> float:
        """The forecast's irradiance over pvlib's clear sky in clear hours (cloud
        cover 5% or less, clear-sky irradiance above 600 W/m^2), the median over
        members and hours: the weather model's own clear sky against pvlib's
        (0.83-0.89 at the 4000 m stand-in site). With fewer than three clear
        hours, the 95th percentile of the ratio over the hours with the sun up
        (the brightest hours stand for clear ones; at least ten of them), else
        1."""
        if "shortwave_radiation" not in self.surface or "cloud_cover" not in self.surface:
            return 1.0
        cs = np.broadcast_to(self.clear_sky(), self.surface["shortwave_radiation"].shape)
        ghi = self.surface["shortwave_radiation"]
        ok = (cs > 600) & (self.surface["cloud_cover"] <= 0.05)
        if ok.sum() >= 3:
            return float(np.median(ghi[ok] / cs[ok]))
        up = cs > 600
        if up.sum() >= 10:
            r = float(np.percentile(ghi[up] / cs[up], 95))
            logger.info(f"the forecast has fewer than three clear hours: its brightest hours give its clear sky at "
                        f"{r:.2f} of pvlib's")  # fmt: skip
            return r
        logger.warning("the forecast has too few hours with the sun up to compare its clear sky with pvlib's: the "
                       "irradiance is taken against pvlib's clear sky as it is")  # fmt: skip
        return 1.0

    def cloud_index(self) -> np.ndarray:
        """The cloud factor (members, times): the forecast's irradiance over
        pvlib's clear sky, divided by the forecast's clear-hour ratio
        (clear_ratio), capped at CLOUD_MAX, and held from the nearest hour with
        the sun up where the clear sky is below CLEAR_MIN; from the cloud cover
        (Kasten and Czeplak: 1 - 0.75 C^3.4) if the forecast has no
        irradiance."""
        if self.cloud_override is not None:
            return self.cloud_override
        if "shortwave_radiation" not in self.surface:
            c = self.surface.get("cloud_cover", np.zeros(self.height.shape[:2]))
            return 1 - 0.75 * c**3.4
        cs = self.clear_sky()
        ok = cs > CLEAR_MIN
        if "clear_ratio" not in self.meta:
            self.meta["clear_ratio"] = self.clear_ratio()
        ratio = self.meta["clear_ratio"]
        k = np.clip(self.surface["shortwave_radiation"] / np.where(ok, cs * ratio, np.nan), 0, CLOUD_MAX)
        if not ok.any():
            return np.ones_like(k)
        t = np.arange(len(cs))
        nearest = np.flatnonzero(ok)[np.abs(t[:, None] - np.flatnonzero(ok)[None]).argmin(1)]
        return np.where(ok, k, k[:, nearest])

    def _window(self, start: pd.Timestamp, duration: float) -> np.ndarray:
        """Indices of the hours from just before start to just after start +
        duration; raises if the forecast does not cover it."""
        t = (self.times - start).total_seconds().to_numpy()
        if t[0] > 0 or t[-1] < duration:
            raise ValueError(f"the forecast ({self.times[0]} to {self.times[-1]}) does not cover {start} + "
                             f"{duration / 3600:.1f} h")  # fmt: skip
        i0 = np.flatnonzero(t <= 0)[-1]
        i1 = np.flatnonzero(t >= duration)[0]
        return np.arange(i0, i1 + 1)

    def wind(self, start, duration: float, member: int | str = 0) -> WindProfile:
        """Wind against height (m AMSL) and time (s from start): 10 m above the
        ground, and the levels above the ground at their mean heights."""
        f = self if self.members == 1 else self.member(member)
        start = _utc(start)
        i = self._window(start, duration)
        t = (self.times[i] - start).total_seconds().to_numpy()
        hz = f.height[0][i].mean(0)
        above = hz > self.site.alt + 50
        heights = list(hz[above])
        speeds = [f.wind_speed[0][i][:, above]]
        dirs = [f.wind_direction[0][i][:, above]]
        if "wind_speed_10m" in f.surface:
            heights = [self.site.alt + 10.0] + heights
            speeds.insert(0, f.surface["wind_speed_10m"][0][i][:, None])
            dirs.insert(0, f.surface["wind_direction_10m"][0][i][:, None])
        return WindProfile.from_speeds(np.array(heights), np.hstack(speeds), np.hstack(dirs), t)

    def air(self, start, duration: float, member: int | str = 0, max_height: float = 8000.0) -> dict:
        """The ISA temperature offset (K) and sea-level pressure (Pa) that fit
        the levels above the ground and below max_height over the window, and
        the rms of the fit's density error (fraction)."""
        f = self if self.members == 1 else self.member(member)
        start = _utc(start)
        i = self._window(start, duration)
        h, T = f.height[0][i], f.temperature[0][i]
        P = np.broadcast_to(self.levels * 100, h.shape)
        use = (h > self.site.alt) & (h < max_height)
        if not use.any():
            use = np.ones_like(h, bool)
        h, T, P = h[use], T[use], P[use]
        dT = float(np.mean(T - isa(h).T))
        # sea-level pressure for this offset: the hydrostatic ratio is fixed by dT
        ratio = P / isa(h, dT, ISA_P0).P
        p0 = float(ISA_P0 * np.exp(np.mean(np.log(ratio))))
        a = isa(h, dT, p0)
        rho = P / (287.053 * T)
        return dict(temperature_offset=dT, sea_level_pressure=p0, rho_rms=float(np.sqrt(np.mean((a.rho / rho - 1) ** 2))))

    def cloud(self, start, duration: float, member: int | str = 0):
        """The cloud factor as a function of seconds from start (an hourly mean
        is put at the middle of its hour)."""
        f = self if self.members == 1 else self.member(member)
        start = _utc(start)
        return CloudSeries((self.times - start).total_seconds().to_numpy() - 1800, f.cloud_index()[0])

    def environment(self, start, duration: float = 6 * 3600.0, member: int | str = "median", sun: Sun | None = None,
                    **kwargs) -> MissionEnvironment:  # fmt: skip
        """A MissionEnvironment from this forecast (see the module docstring).
        Pass `sun` to reuse a tabulated sun (only its cloud factor changes)."""
        start = _utc(start)
        site_start = start.tz_convert(self.site.tz) if self.site.tz else start
        a = self.air(start, duration, member)
        cloud = self.cloud(start, duration, member)
        env = MissionEnvironment(self.site, site_start, duration, temperature_offset=a["temperature_offset"],
                                 sea_level_pressure=a["sea_level_pressure"], wind=self.wind(start, duration, member),
                                 cloud=cloud, sun=None if sun is None else _with_cloud(sun, cloud),
                                 solar=kwargs.pop("solar", True), **kwargs)  # fmt: skip
        env.forecast = dict(describe=self.describe(), member=member, **a)
        return env

    def environments(self, start, duration: float = 6 * 3600.0, **kwargs) -> list[MissionEnvironment]:
        """One environment per member, sharing one tabulated sun."""
        first = self.environment(start, duration, 0, **kwargs)
        return [first] + [self.environment(start, duration, m, sun=first.sun, **kwargs) for m in range(1, self.members)]

    def summary(self, start, duration: float) -> pd.DataFrame:
        """Per member, over the window: mean wind speed at each level and at
        10 m, the temperature offset and the mean cloud factor in daylight."""
        start = _utc(start)
        i = self._window(start, duration)
        t = (self.times[i] - start).total_seconds().to_numpy()
        inside = (t >= 0) & (t <= duration + 3600)
        cs = self.clear_sky()[i][inside]
        k = self.cloud_index()[:, i][:, inside]
        rows = []
        for m in range(self.members):
            r = dict(member=m)
            for j, p in enumerate(self.levels):
                r[f"wind_{p:.0f}hPa"] = float(self.wind_speed[m][i][inside, j].mean())
            if "wind_speed_10m" in self.surface:
                r["wind_10m"] = float(self.surface["wind_speed_10m"][m][i][inside].mean())
            r.update({k_: v for k_, v in self.member(m).air(start, duration).items() if k_ != "rho_rms"})
            r["cloud_factor"] = float((k[m] * cs).sum() / cs.sum()) if cs.sum() > 0 else np.nan
            rows.append(r)
        return pd.DataFrame(rows)


def _fill(a: np.ndarray) -> np.ndarray:
    """Fill gaps along the time axis (axis 1) by linear interpolation."""
    a = a.copy()
    t = np.arange(a.shape[1])
    for m in range(a.shape[0]):
        for j in range(a.shape[2]):
            col = a[m, :, j]
            ok = np.isfinite(col)
            if ok.any() and not ok.all():
                a[m, :, j] = np.interp(t, t[ok], col[ok])
    return a


def _with_cloud(sun: Sun, cloud) -> Sun:
    import copy

    s = copy.copy(sun)
    s.cloud = cloud
    return s


# --- past days as members --------------------------------------------------------------


def analogue_forecast(site: Site, day, years=(2024, 2025, 2026), window_days: int = 14,
                      folder: Path | str | None = None, offline: bool = False) -> Forecast:  # fmt: skip
    """Past weather around the same date as members: for each year, the days
    within +-window_days of `day`'s month and day, each put onto `day` (the
    same UTC hours, 36 of them from midnight), from the historical forecast archive. For planning further
    ahead than a forecast reaches: the spread is the season's, not a
    forecast's. One download (cached) per year."""
    day = pd.Timestamp(day).normalize()
    if day.tzinfo is None:
        day = day.tz_localize("UTC")
    parts = []
    for y in years:
        centre = day.replace(year=y)
        f = get_forecast(site, centre - pd.Timedelta(days=window_days), centre + pd.Timedelta(days=window_days + 2),
                         kind="historical", folder=folder, offline=offline)  # fmt: skip
        parts.append((centre, f))
    hours = pd.date_range(day, day + pd.Timedelta(hours=36), freq="h")
    members, labels = [], []
    for centre, f in parts:
        for d in range(-window_days, window_days + 1):
            src = centre + pd.Timedelta(days=d)
            idx = f.times.get_indexer(src + (hours - day))
            if (idx < 0).any():
                continue
            members.append((f, idx))
            labels.append(f"{src:%Y-%m-%d}")
    if not members:
        raise ValueError("no analogue days found")
    levels = members[0][0].levels
    for f, _ in members:
        if not np.array_equal(f.levels, levels):
            raise ValueError("analogue years have different levels")

    def cat(get):
        return np.concatenate([get(f)[:, idx] for f, idx in members], axis=0)

    surf_keys = set.intersection(*(set(f.surface) for f, _ in members))
    meta = dict({k: v for k, v in parts[0][1].meta.items() if k != "clear_ratio"}, kind="analogue", days=labels, years=list(years), window_days=window_days,
                fetched=str(max(f.fetched for _, f in parts)))  # fmt: skip
    return Forecast(site, hours, levels, cat(lambda f: f.height), cat(lambda f: f.wind_speed),
                    cat(lambda f: f.wind_direction), cat(lambda f: f.temperature),
                    {k: cat(lambda f, k=k: f.surface[k]) for k in surf_keys}, meta)  # fmt: skip


# --- the measurement now, the forecast ahead ---------------------------------------------


def blend_wind(forecast: WindProfile, measured: WindProfile | None, t_now: float, tau: float = 3600.0,
               band: float = 500.0, horizon: float = 12 * 3600.0) -> WindProfile:  # fmt: skip
    """The forecast's wind plus the difference between the measured wind (e.g.
    ArduPilot's, by height) and the forecast's at t_now, the difference fading
    with the time ahead (e-folding tau, s) and with the height beyond the
    measured heights (to nothing over `band` m). Times are those of the
    forecast profile (s from the environment's start)."""
    if measured is None:
        return forecast
    ft = forecast.times if forecast.times is not None else np.array([t_now])
    later = ft[(ft > t_now) & (ft <= t_now + horizon)]
    times = np.unique(np.r_[t_now + tau * np.array([0, 0.25, 0.5, 1, 2, 3]), later])
    heights = np.unique(np.r_[forecast.heights, measured.heights])
    T, H = np.meshgrid(times, heights, indexing="ij")
    fe, fn = forecast(H, T)
    f0e, f0n = forecast(heights, np.full_like(heights, t_now))
    me, mn = measured(heights)
    lo, hi = measured.heights.min(), measured.heights.max()
    w_h = np.clip(1 - np.maximum(lo - heights, heights - hi).clip(0) / band, 0, 1)
    w_t = np.exp(-(times - t_now) / tau)[:, None]
    return WindProfile(heights, fe + (me - f0e) * w_h * w_t, fn + (mn - f0n) * w_h * w_t, times)


@dataclass
class CloudSeries:
    """A cloud factor against time (s), interpolated linearly and held at the
    ends (a class, not a closure, so environments pickle for worker processes)."""

    t: np.ndarray
    k: np.ndarray

    def __call__(self, t):
        return np.interp(t, self.t, self.k)


@dataclass
class BlendedCloud:
    """See blend_cloud."""

    forecast: object
    r: float
    t_now: float
    tau: float
    cap: float = 1.2

    def __call__(self, t):
        t = np.asarray(t, float)
        fade = np.exp(-np.clip(t - self.t_now, 0, None) / self.tau) if self.tau > 0 else (t <= self.t_now).astype(float)
        return np.clip(np.asarray(self.forecast(t), float) * (1 + (self.r - 1) * fade), 0.0, self.cap)


def blend_cloud(forecast_cloud, ratio_now: float, t_now: float, tau: float = 1800.0, cap: float = 1.2):
    """The cloud factor ahead: the forecast's, times the measured over forecast
    factor now (ratio_now, the measured over clear-sky solar power, against the
    forecast's factor at t_now), that correction fading with the time ahead
    (e-folding tau, s). The measured ratio also carries any error in the cells'
    modelled efficiency; tau = inf keeps it, tau = 0 takes the forecast alone."""
    c_now = float(np.asarray(forecast_cloud(t_now)))
    return BlendedCloud(forecast_cloud, float(ratio_now) / max(c_now, 0.05), t_now, tau, cap)
