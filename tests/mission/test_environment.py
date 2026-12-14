import numpy as np
import pandas as pd
import pytest
from pytest import approx

from acdesign.atmosphere import Atmosphere
from acdesign.mission.environment import MissionEnvironment, Site, Sun, WindProfile, isa, wind_from

CHILE = Site(-23.0, -67.8, 4000.0, "America/Santiago", "altiplano")


def test_isa_matches_the_table_and_takes_an_offset():
    for h in (0, 4000, 6000):
        assert isa(h).rho[0] == approx(Atmosphere.alt(h).rho, rel=2e-3)
    warm, std = isa(4000, 10), isa(4000)
    assert warm.T[0] == approx(std.T[0] + 10)
    assert warm.P[0] > std.P[0] and warm.rho[0] < std.rho[0]
    assert isa(15000).P[0] == approx(12045, rel=1e-3)


def test_wind_from_is_meteorological():
    e, n = wind_from(10, 270)  # a westerly blows towards the east
    assert (e, n) == (approx(10), approx(0, abs=1e-9))


def test_wind_profile_interpolates_height_and_time():
    w = WindProfile.from_speeds([0, 1000], [[2, 10], [4, 20]], 0, times=[0, 100])  # northerlies
    e, n = w(np.array([500, 500, 5000]), np.array([0, 50, 100]))
    assert n == approx([-6, -9, -20]) and e == approx(0, abs=1e-9)
    u = WindProfile.uniform(5, 90)
    assert u(np.array([0, 3000]))[0] == approx([-5, -5])


def test_wind_profile_gives_a_flightdata_wind_model():
    pytest.importorskip("flightdata")
    w = WindProfile.from_speeds([4000, 5000], [5, 15], 180)
    p = w.wind_model(origin_height=4000)(np.array([0.0, 500.0, 1000.0]))
    assert p.y == approx([5, 10, 15]) and p.x == approx(0, abs=1e-9)


def test_wind_profile_from_a_logged_state():
    alt = np.r_[np.full(200, 4100.0), np.full(200, 4500.0)]
    s = pd.DataFrame(dict(alt=alt, wind_e=np.where(alt < 4200, 1.0, 3.0), wind_n=0.0))
    w = WindProfile.from_state(s)
    assert w(np.array([4100, 4500]))[0] == approx([1, 3])


def test_sun_at_noon_in_the_southern_summer():
    pytest.importorskip("pvlib")
    sun = Sun(CHILE, CHILE.time("2027-02-10 12:00"), 4 * 3600)
    z, a = sun.position(np.array([0.0, 2 * 3600]))
    assert np.degrees(z[1]) < 15  # nearly overhead at 14:00 local (solar noon near 13:30)
    d = sun.direction(np.array([7200.0]))
    assert np.linalg.norm(d, axis=-1) == approx(1)
    irr = sun.irradiance(np.array([7200.0, 7200.0]), np.array([0.0, 6000.0]))
    assert 900 < irr["dni"][0] < irr["dni"][1] < 1361  # more direct light higher up
    assert irr["ghi"][1] == approx(irr["dni"][1] * np.cos(z[1]) + irr["dhi"][1], rel=0.02)
    half = Sun(CHILE, CHILE.time("2027-02-10 12:00"), 3600, cloud=0.5)
    assert half.irradiance(0.0, 4000.0)["ghi"] == approx(0.5 * sun.irradiance(0.0, 4000.0)["ghi"], rel=1e-6)


def test_no_sun_at_night():
    pytest.importorskip("pvlib")
    sun = Sun(CHILE, CHILE.time("2027-02-10 23:00"), 3600)
    assert sun.irradiance(np.array([0.0, 3600.0]), 4000.0)["ghi"] == approx(0)


def test_mission_environment_gives_a_flightdata_environment():
    pytest.importorskip("flightdata")
    env = MissionEnvironment(CHILE, CHILE.time("2027-02-10 12:00"), 3600, temperature_offset=-5,
                             wind=WindProfile.uniform(8, 90))  # fmt: skip
    t = np.array([0.0, 10.0, 20.0])
    h = np.array([4000.0, 5000.0, 6000.0])
    e = env.at(t, h)
    assert e["rho"] == approx(isa(h, -5).rho) and e["wind_e"] == approx(-8)
    fe = env.environment(t, h)
    assert len(fe) == 3 and fe.atm.rho == approx(e["rho"]) and fe.wind.x == approx(-8)
    assert env.origin.rotation.transform_point(__import__("geometry").PX()).y[0] == approx(1)  # north is y


def test_wind_lookup_matches_the_flightdata_wind_model():
    """The direct table lookup gives what the WindModel gives, with and without time."""
    w = WindProfile([4000.0, 5000.0, 6000.0], [1.0, 4.0, 2.0], [0.0, -2.0, 3.0])
    h = np.array([3500.0, 4250.0, 5600.0, 7000.0])
    p = w.model(h, np.zeros_like(h))
    e, n = w(h)
    assert e == approx(p.x) and n == approx(p.y)
    wt = WindProfile([4000.0, 6000.0], [[1.0, 3.0], [5.0, 7.0]], [[0.0, 0.0], [2.0, -2.0]], times=[0.0, 600.0])
    t = np.array([0.0, 150.0, 300.0, 900.0])
    p = wt.model(h, t)
    e, n = wt(h, t)
    assert e == approx(p.x) and n == approx(p.y)
