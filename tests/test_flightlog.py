from pathlib import Path

import numpy as np
import pandas as pd
from pytest import approx

from acdesign.atmosphere import ISA_RHO0, Atmosphere, isa_temperature, pressure_altitude
from acdesign.flightlog import WindowRules, estimate_airspeed_scale, steady_samples, steady_windows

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



def test_steady_samples_give_the_energy_rate_at_every_sample():
    s = state()
    s.loc[s.t < 60, "tas"] = 15 + 0.1 * s.t[s.t < 60]  # speeding up 0.1 m/s^2 in the glide
    g = steady_samples(s, "glide", WindowRules(settle=2), smooth=3.0)
    # 60 s less 2 s settling, less 1.5 s of fit half-width at each end, at 10 Hz
    assert len(g) == approx(10 * (60 - 2 - 3), abs=2)
    assert g.climb.to_numpy() == approx(-0.8)
    assert g.dVdt.to_numpy() == approx(0.1)
    assert g.edot.to_numpy() == approx(-0.8 * G + g.tas.to_numpy() * 0.1)
    assert steady_samples(s, "glide", smooth=100.0).empty  # no run is long enough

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


def test_flight_state_from_flightdata_columns():
    """flight_state reads a flightdata.Flight's columns: instance suffixes for BAT,
    ISA density from the static pressure, true airspeed and the yaw wrap."""
    from types import SimpleNamespace

    from acdesign.flightlog import LogSetup, flight_state

    t = np.arange(0, 10, 0.04)  # ATT at 25 Hz
    atm = Atmosphere.alt(4000)
    n = len(t)
    data = pd.DataFrame(
        dict(
            time_flight=t, pos_latitude=-23.0, pos_longitude=-67.0, pos_altitude=4000.0,
            velocity_N=10.0, velocity_E=0.0, velocity_D=1.0, wind_N=2.0, wind_E=0.0,
            attitude_roll=0.1, attitude_pitch=0.05, attitude_yaw=np.where(t < 5, 2 * np.pi - 0.01, 0.01),
            air_pressure=atm.p, air_speed=12.0, ctun_throttle=40.0,
            battery_voltage=22.0, battery_current=5.0, battery_totalenergy=1.5,
            battery_voltage_1=22.0, battery_current_1=3.0, battery_totalenergy_1=1.0,
            battery_voltage_2=20.0, battery_current_2=-2.0,
            acceleration_x=0.5, acceleration_y=0.0, acceleration_z=-9.8, flightmode_b=10,
        ),
        index=range(n),
    )  # fmt: skip
    data.loc[3::7, "air_speed"] = np.nan  # merged slower signals leave gaps
    log = type("Log", (), {"path": Path("fake.bin"), "__contains__": lambda self, k: False})()
    s = flight_state(log, LogSetup(propulsion_batteries=(0, 1), solar_batteries=(2,), airspeed_scale=1.05),
                     flight=SimpleNamespace(data=data))  # fmt: skip

    assert len(s) == 100 and s.t.diff().iloc[1:].to_numpy() == approx(0.1)
    assert s.rho.to_numpy() == approx(atm.rho, rel=2e-3)
    assert s.tas.to_numpy() == approx(12 * 1.05 * np.sqrt(ISA_RHO0 / s.rho))
    assert s.vz.to_numpy() == approx(-1.0)
    assert s.power_prop.to_numpy() == approx(22 * 5 + 22 * 3)
    assert s.power_solar.to_numpy() == approx(-40)
    assert s.current.to_numpy() == approx(8) and s.energy_used.to_numpy() == approx(2.5)
    assert s.throttle.to_numpy() == approx(40) and (s["mode"] == 10).all()
    assert ((s.yaw < 0.02) | (s.yaw > 2 * np.pi - 0.02)).all()  # no swing through pi at the wrap
    assert "aoa" not in s


def _flight_with_a_dropout(lost: tuple[float, float]):
    """A minute of telemetry at 4 Hz in an unsteady, banking descent, with
    nothing received between the two times."""
    from types import SimpleNamespace

    t = np.arange(0, 60, 0.25)
    t = t[(t <= lost[0]) | (t >= lost[1])]
    data = pd.DataFrame(
        dict(
            time_flight=t, pos_latitude=52.0, pos_longitude=-1.0, pos_altitude=200 - t, velocity_N=12.0, velocity_E=0.0,
            velocity_D=1.0, attitude_roll=0.0, attitude_pitch=0.0, attitude_yaw=0.0, air_pressure=99000.0,
            air_speed=12.0, ctun_throttle=0.0, battery_voltage=22.0, battery_current=1.0, battery_totalenergy=t / 100,
        )
    )  # fmt: skip
    return SimpleNamespace(data=data)


def test_a_telemetry_dropout_is_not_steady_flight():
    """The straight line across a dropout must not count as a steady glide."""
    from acdesign.flightlog import flight_state
    from acdesign.live.bins import performance_bins
    from acdesign.performance.model import PerformanceModel
    from acdesign.mission.replay import replay

    fl = _flight_with_a_dropout((20.0, 45.0))
    s = flight_state(fl, rate=5.0, name="dropout")
    assert s.gap.to_numpy() == approx(((s.t > 20.01) & (s.t < 44.99)).to_numpy())
    assert s.energy_used.iloc[-1] == approx(s.t.iloc[-1] / 100, rel=0.01)  # the count goes on across it
    w = steady_windows(s, "glide")
    assert len(w) and not ((w.t1 > 20.2) & (w.t0 < 44.8)).any()
    model = PerformanceModel.load(Path(__file__).parents[1] / "examples/solar_plane/mace2/mace2_predicted.json")
    b = performance_bins(model, s)
    assert len(b) and not ((b.t > 21) & (b.t < 44)).any()
    r = replay(model, s, mask=np.ones(len(s), bool))
    assert not ((r.t > 20.2) & (r.t < 44.8)).any()


def test_ordinary_telemetry_has_no_gaps():
    from acdesign.flightlog import flight_state

    assert not flight_state(_flight_with_a_dropout((20.0, 20.0)), rate=5.0, name="whole").gap.any()
