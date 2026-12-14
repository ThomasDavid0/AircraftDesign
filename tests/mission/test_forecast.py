"""Forecasts: a cached Open-Meteo download (tests/data/forecasts: the stand-in
site, 10-11 February 2026 from the historical forecast archive; weather data by
Open-Meteo.com, CC BY 4.0) read offline into the environment."""

import copy
import shutil
import urllib.error
from pathlib import Path

import numpy as np
import pandas as pd
import pytest
from pytest import approx

pytest.importorskip("pvlib")

from acdesign.mission import forecast as fc  # noqa: E402
from acdesign.mission.environment import Site  # noqa: E402

DATA = Path(__file__).parents[1] / "data" / "forecasts"
SITE = Site(-22.95, -67.80, 4000.0, "America/Santiago", "stand-in")
START = pd.Timestamp("2026-02-10 09:00", tz="America/Santiago")


@pytest.fixture
def f():
    return fc.get_forecast(SITE, "2026-02-10", "2026-02-11", kind="historical", folder=DATA, offline=True)


def test_reads_the_cached_forecast_offline(f):
    assert f.members == 1 and len(f.times) == 48
    assert list(f.levels) == [600, 550, 500, 450, 400]
    assert np.all(np.diff(f.height[0].mean(0)) > 0)  # levels go up
    assert "past weather" in f.describe()
    with pytest.raises(FileNotFoundError):
        fc.get_forecast(SITE, "2026-02-12", "2026-02-13", kind="historical", folder=DATA, offline=True)


def test_air_from_the_levels(f):
    a = f.air(START, 6 * 3600)
    assert 10 < a["temperature_offset"] < 30  # the altiplano in summer is far warmer than the ISA
    assert a["rho_rms"] < 0.02
    env = f.environment(START, 6 * 3600)
    i = f.times.get_indexer([pd.Timestamp("2026-02-10 15:00", tz="UTC")])[0]
    h, T, P = f.height[0, i, 0], f.temperature[0, i, 0], f.levels[0] * 100
    assert env.at(3 * 3600, h)["rho"] == approx(P / (287.053 * T), rel=0.02)


def test_wind_against_height_and_time(f):
    w = f.wind(START, 6 * 3600)
    assert w.heights[0] == approx(SITE.alt + 10)
    assert len(w.heights) == 6 and w.times[0] <= 0 and w.times[-1] >= 6 * 3600
    i = f.times.get_indexer([pd.Timestamp("2026-02-10 15:00", tz="UTC")])[0]
    t = (f.times[i] - START).total_seconds()
    e, n = w(w.heights[3], t)
    ee, nn = fc.wind_from(f.wind_speed[0, i, 2], f.wind_direction[0, i, 2])
    assert (float(e), float(n)) == (approx(ee, abs=1e-6), approx(nn, abs=1e-6))


def test_cloud_factor_is_against_the_forecasts_own_clear_sky(f):
    assert 0.75 < f.clear_ratio() < 0.95  # the weather model's clear sky is below pvlib's here
    k = f.cloud_index()[0]
    assert np.all((k >= 0) & (k <= fc.CLOUD_MAX))
    clear = (f.surface["cloud_cover"][0] < 0.05) & (f.clear_sky() > 600)
    assert np.median(k[clear]) == approx(1, abs=0.03)
    env = f.environment(START, 6 * 3600)
    assert 0 < env.sun.cloud_factor(3600.0) <= fc.CLOUD_MAX


def test_members_and_the_median(f):
    two = copy.deepcopy(f)
    for name in ("height", "wind_speed", "wind_direction", "temperature"):
        a = getattr(f, name)
        setattr(two, name, np.concatenate([a, a + (2 if name == "wind_speed" else 0)]))
    two.surface = {k: np.concatenate([v, v]) for k, v in f.surface.items()}
    assert two.members == 2
    assert two.member(1).wind_speed[0] == approx(f.wind_speed[0] + 2)
    assert two.member("median").wind_speed[0] == approx(f.wind_speed[0] + 1)
    envs = two.environments(START, 3600)
    assert len(envs) == 2 and envs[1].sun.t is envs[0].sun.t  # one tabulated sun
    s = two.summary(START, 3600)
    assert s.wind_600hPa[1] == approx(s.wind_600hPa[0] + 2)


def test_falls_back_to_the_cache_when_the_download_fails(tmp_path, monkeypatch):
    for p in DATA.glob("*.json"):
        shutil.copy(p, tmp_path)

    def offline(*a, **k):
        raise urllib.error.URLError("no internet")

    monkeypatch.setattr(fc, "_get", offline)
    # a historical one is used from the cache whatever its age; a forecast would be fetched, and falls back
    g = fc.get_forecast(SITE, "2026-02-10", "2026-02-11", kind="historical", folder=tmp_path)
    assert g.members == 1
    with pytest.raises(ConnectionError):
        fc.get_forecast(SITE, "2026-02-10", "2026-02-11", kind="forecast", folder=tmp_path)
    for p in tmp_path.glob("historical_*.json"):
        p.rename(p.with_name(p.name.replace("historical_", "forecast_")))
    for p in tmp_path.glob("forecast_*.json"):
        raw = p.read_text().replace('"kind": "historical"', '"kind": "forecast"')
        p.write_text(raw)
    g = fc.get_forecast(SITE, "2026-02-10", "2026-02-11", kind="forecast", folder=tmp_path, max_age=0)
    assert "old" in g.describe() and g.age() > 0
