import numpy as np
import pytest
from pytest import approx

from acdesign.mission.battery import Battery
from acdesign.mission.feasibility import feasibility
from acdesign.mission.simulator import SimSettings, Simulator
from acdesign.mission.waypoints import Goto, Land, Loiter, SetSpeed, Takeoff
from acdesign.mission.environment import WindProfile
from acdesign.performance.model import QuadraticPolar
from tests.mission.test_simulator import BATTERY, env, model

pytest.importorskip("pvlib")

LEGS = [Takeoff(4200.0), Goto(0.0, 3000.0, 4200.0), Loiter(0.0, 3000.0, 4200.0, 80.0, turns=2), Land(0.0, 0.0)]


def test_a_feasible_mission_at_all_ends():
    m = model()
    m.polars = {e: QuadraticPolar(cd0, 0.012) for e, cd0 in zip(("low", "likely", "high"), (0.019, 0.021, 0.024))}
    r = feasibility(Simulator(m, BATTERY, env(), SimSettings()), LEGS)
    s = r.summary.set_index("end")
    # at the high end the 600 W propulsion limit cuts the 5 m/s takeoff climb back
    assert r.feasible["low"] and not r.feasible["high"]
    high = r.legs[(r.legs.end == "high") & (r.legs.kind == "Takeoff")].iloc[0]
    assert high.problems == "climb power" and 3 < high.climb_achieved < 5
    assert s.energy_load_wh["low"] < s.energy_load_wh["likely"] < s.energy_load_wh["high"]
    assert s.energy_solar_wh["low"] > s.energy_solar_wh["likely"] > s.energy_solar_wh["high"]
    assert np.isinf(s.point_of_no_return_min).all()  # always enough to get home
    assert set(r.legs.kind) == {"Takeoff", "Goto", "Loiter", "Land"} and len(r.legs) == 12
    assert "| end | feasible |" in r.to_markdown()


def test_a_small_battery_lands_below_the_reserve_and_has_a_point_of_no_return():
    small = Battery(4, 3.0, 0.05, reserve=0.3)
    long = [Takeoff(4200.0), Goto(0.0, 15000.0, 4200.0), Land(0.0, 0.0)]
    r = feasibility(Simulator(model(False), small, env(solar=False), SimSettings()), long, ends=("likely",))
    s = r.summary.iloc[0]
    assert not s.feasible and "lands below the reserve" in s.problems
    assert 0 < s.point_of_no_return_min < s.duration_min


def test_slow_and_into_wind_and_steep_turns_are_flagged():
    w = WindProfile.uniform(15.0, 0.0)  # northerly, 15 m/s; 13 m/s EAS is 16 m/s true at 4200 m
    legs = [Takeoff(4200.0), SetSpeed(13.0), Goto(0.0, 2000.0, 4200.0), Land(0.0, 0.0)]
    sim = Simulator(model(False), BATTERY, env(w, solar=False), SimSettings(max_bank=np.radians(60)))
    r = feasibility(sim, legs, ends=("likely",))
    goto = r.legs[r.legs.kind == "Goto"].iloc[0]
    assert goto.min_ground_speed == approx(1, abs=0.3) and "ground speed" in goto.problems
    assert not r.feasible["likely"]


def test_the_point_of_no_return_is_from_the_launch():
    """The same mission launched two hours into the environment has the same
    point of no return."""
    small = Battery(4, 3.0, 0.05, reserve=0.3)
    long = [Takeoff(4200.0), Goto(0.0, 15000.0, 4200.0), Land(0.0, 0.0)]
    sim = Simulator(model(False), small, env(solar=False), SimSettings())
    now, later = (feasibility(sim, long, ends=("likely",), t0=t0).summary.iloc[0] for t0 in (0.0, 7200.0))
    assert later.point_of_no_return_min == approx(now.point_of_no_return_min, abs=0.01)
    assert later.point_of_no_return_min < later.duration_min


def test_going_below_the_reserve_on_the_way_is_reported():
    """A pack that starts under the reserve and is charged above it by the sun lands with a margin, but was below."""
    big_sun = Loiter(0.0, 0.0, 4200.0, 100.0, time=3 * 3600.0)
    r = feasibility(Simulator(model(), Battery(4, 10.0, 0.05, reserve=0.3), env(), SimSettings()), [Takeoff(4200.0), big_sun],
                    ends=("low",), soc0=0.25)  # fmt: skip
    s = r.summary.iloc[0]
    assert s.min_margin_wh < 0 and s.soc_min <= 0.25 and s.min_margin_wh <= s.margin_wh
