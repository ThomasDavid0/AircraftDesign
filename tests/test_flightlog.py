import numpy as np
import pandas as pd
from pytest import approx

from acdesign.atmosphere import ISA_RHO0, Atmosphere, isa_temperature, pressure_altitude
from acdesign.flightlog import WindowRules, estimate_airspeed_scale, steady_windows

G = 9.80665


def test_pressure_altitude_matches_the_table():
    for h in (0, 4000, 6000):
        atm = Atmosphere.alt(h)
        assert pressure_altitude(atm.p) == approx(h, abs=10)  # the table is geometric height
        assert isa_temperature(pressure_altitude(atm.p)) == approx(atm.T, abs=0.1)


def state(n=1200, rate=10.0) -> pd.DataFrame:
    """60 s glide at 15 m/s sinking 0.8 m/s, then 60 s powered and level."""
    t = np.arange(n) / rate
    glide = t < 60
    alt = np.where(glide, 500 - 0.8 * t, 500 - 0.8 * 60)
    return pd.DataFrame(
        dict(
            t=t, tas=15.0, eas=15.0, rho=1.2, mu=1.8e-5, alt=alt, roll=0.02,
            throttle=np.where(glide, 0.0, 40.0), power_prop=np.where(glide, 12.0, 120.0), power_solar=0.0,
        )
    )  # fmt: skip


def test_steady_windows_finds_glides_and_powered_flight():
    s = state()
    g = steady_windows(s, "glide", WindowRules(window=8, settle=2))
    p = steady_windows(s, "powered", WindowRules(window=8, settle=2))
    assert len(g) == 7 and len(p) == 7  # (60 - 2) // 8
    assert g.climb.to_numpy() == approx(-0.8)
    assert g.edot.to_numpy() == approx(-0.8 * G)
    assert p.climb.to_numpy() == approx(0, abs=1e-9)
    assert p.power_prop.to_numpy() == approx(120)


def test_steady_windows_skip_turns_and_unsteady_speed():
    s = state()
    s.loc[s.t.between(20, 40), "roll"] = 0.5
    s.loc[s.t > 60, "tas"] = 15 + 3 * np.sin(s.t[s.t > 60])
    g = steady_windows(s, "glide")
    assert len(g) == 4  # 2-20 s and 42-60 s after settling: two 8 s windows in each
    assert len(steady_windows(s, "powered")) == 0


def test_airspeed_scale_from_the_wind_triangle():
    rng = np.random.default_rng(0)
    t = np.arange(0, 600, 0.5)
    yaw = np.mod(t / 30, 2 * np.pi)  # flying circles
    tas_true = 16.0
    wind_n, wind_e = 3.0, -2.0
    s = pd.DataFrame(
        dict(
            t=t, yaw=yaw, vz=0.0, tas=tas_true / 1.08,
            vn=tas_true * np.cos(yaw) + wind_n + rng.normal(0, 0.2, len(t)),
            ve=tas_true * np.sin(yaw) + wind_e + rng.normal(0, 0.2, len(t)),
        )
    )  # fmt: skip
    r = estimate_airspeed_scale(s)
    assert r["scale"] == approx(1.08, abs=0.005)
    assert r["wind_n"][0] == approx(wind_n, abs=0.1)
    assert ISA_RHO0 == 1.225
