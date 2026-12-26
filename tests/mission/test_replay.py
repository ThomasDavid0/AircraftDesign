import numpy as np
import pandas as pd
from pytest import approx

from acdesign.mission.replay import airborne, compare_by_item, replay, replay_summary
from tests.performance.test_model import true_model


def flight(n=3000, rate=10.0) -> pd.DataFrame:
    t = np.arange(n) / rate
    fly = (t > 20) & (t < 280)
    alt = np.where(fly, 4100.0, 4000.0)
    m = true_model()
    tas = np.where(fly, 15.0, 0.0)
    op = m.operate(np.maximum(tas, 1), 1.0, None)
    return pd.DataFrame(dict(
        t=t, tas=tas, alt=alt, vz=0.0, roll=0.0, pitch=0.0, yaw=0.0, rho=1.0, temperature=270.0,
        throttle=np.where(fly, 40.0, 0.0), power_prop=np.where(fly, op["power"], 5.0), power_solar=0.0,
        mode=10, mission_item=np.where(t < 150, 1, np.where(t < 200, 2, 1)),
    ))  # fmt: skip


def test_airborne_span():
    f = flight()
    a = airborne(f)
    assert f.t[a].min() == approx(20.1, abs=1) and f.t[a].max() == approx(280, abs=1)


def test_replay_of_a_flight_flown_by_the_model_matches():
    rep = replay(true_model(), flight())
    s = replay_summary(rep)
    assert s["load_ratio"] == approx(1, rel=1e-3)
    assert s["solar_likely"] == 0 and np.isnan(s["solar_ratio"])


def test_compare_by_item_counts_passes():
    f = flight()
    sim = pd.DataFrame(dict(t=f.t, item=f.mission_item, power_load=f.power_prop, power_solar=0.0))
    c = compare_by_item(sim, f)
    assert c[["item", "npass"]].values.tolist() == [[1, 0], [2, 0], [1, 1]]
    assert c.log_duration.to_numpy() == approx([130, 50, 80], abs=0.5)


def test_the_sun_is_at_the_states_time_not_the_takeoffs():
    """replay_environment starts at the state's first sample; the time on the
    ground before the takeoff counts."""
    seen = {}

    class Env:
        def at(self, t, h):
            seen["t"] = t
            return {}

    f = flight()
    rep = replay(true_model(), f, Env())
    assert seen["t"][0] == approx(rep.t.iloc[0] - f.t.iloc[0]) and seen["t"][0] > 15
