from dataclasses import dataclass

import numpy as np
import pytest
from pytest import approx

from acdesign.mission.monte_carlo import blended_model, draw, monte_carlo
from acdesign.mission.optimise import optimise
from acdesign.mission.simulator import SimSettings
from acdesign.mission.waypoints import Pattern
from acdesign.performance.model import MomentumPropulsion, PerformanceModel, QuadraticPolar
from acdesign.performance.solar import SolarArray

pytest.importorskip("pvlib")

from .test_simulator import BATTERY, LEGS, env  # noqa: E402


def spread_model() -> PerformanceModel:
    polars = {"low": QuadraticPolar(0.018, 0.011), "likely": QuadraticPolar(0.021, 0.012),
              "high": QuadraticPolar(0.026, 0.014)}  # fmt: skip
    props = {e: MomentumPropulsion(2, 0.3, eff, idle_power=40.0, off_power=12.0, max_power=600.0)
             for e, eff in (("low", 0.66), ("likely", 0.6), ("high", 0.52))}  # fmt: skip
    sol = SolarArray.flat(0.85, {"low": 0.16, "likely": 0.15, "high": 0.13})
    return PerformanceModel("spread", 4.5, 1.28, 0.26, 1.1, polars, props, solar=sol)


def test_blended_model_runs_between_the_ends():
    m = spread_model()
    args = (16.0, 0.8, None, None, 1.0, 0.5)
    for u, end in ((-1, "low"), (0, "likely"), (1, "high")):
        b = blended_model(m, u, u, u)
        assert float(b.operate(*args)["power"]) == approx(float(m.operate(*args, end=end)["power"]))
        assert b.solar.efficiency["likely"] == approx(m.solar.efficiency[end])
    half = float(blended_model(m, 0.5, 0, 0).operate(*args)["power"])
    lo, hi = (float(m.operate(*args, end=e)["power"]) for e in ("likely", "high"))
    assert lo < half < hi  # the polar alone, half way
    only_prop = float(blended_model(m, 0, 1, 0).operate(*args)["power"])
    assert lo < only_prop < hi


def test_draws_are_within_the_ends():
    d = draw(500, members=3, seed=1)
    for c in ("u_polar", "u_propulsion", "u_solar"):
        assert d[c].between(-1, 1).all() and abs(d[c].mean()) < 0.1
    assert set(d.member) == {0, 1, 2}


def test_monte_carlo_gives_probabilities_and_legs():
    envs = [env(), env(start="2027-02-10 16:30")]  # the second lands into the evening: less sun
    rep = monte_carlo(spread_model(), BATTERY, envs, SimSettings(airspeed=15, dt=2.0), LEGS, n=12, workers=1)
    p = rep.probabilities
    assert p["n"] == 12 and 0 <= p["above_reserve"] <= 1
    legs = rep.leg_probabilities()
    assert list(legs.kind)[:1] == ["Takeoff"] and legs.flown.max() == approx(1)
    s = rep.samples
    assert (s.min_margin_wh <= s.margin_wh + 1e-9).all()
    assert s.groupby("member").energy_solar_wh.mean()[0] > s.groupby("member").energy_solar_wh.mean()[1]
    assert "draws" in rep.to_markdown()


def test_monte_carlo_in_worker_processes_matches():
    legs = [*LEGS[:3], Pattern(0.0, 2000.0, 15.0, 0.0, 4250, 4350, duration=120.0, radius_m=120.0), LEGS[-1]]
    a = monte_carlo(spread_model(), BATTERY, env(), SimSettings(airspeed=15, dt=2.0), legs, n=4, workers=1)
    b = monte_carlo(spread_model(), BATTERY, env(), SimSettings(airspeed=15, dt=2.0), legs, n=4, workers=2)
    assert a.samples.margin_wh.to_numpy() == approx(b.samples.margin_wh.to_numpy())


@dataclass(frozen=True)
class P:
    x: float = 0.0
    y: float = 0.0
    z: float = 5.0  # not searched


def test_optimise_finds_the_top_within_bounds():
    def f(p):
        return -((p.x - 1.3) ** 2) - (p.y + 0.4) ** 2 - p.z, None

    r = optimise(f, P(), dict(x=(-2.0, 1.0), y=(-2.0, 2.0)), dict(x=0.5, y=0.5), dict(x=0.01, y=0.01))
    assert r.best.x == approx(1.0)  # at the bound
    assert r.best.y == approx(-0.4, abs=0.01) and r.best.z == 5.0
    assert r.score == approx(-0.09 - 5, abs=1e-3) and r.evaluations < 200
    assert np.all(np.diff(r.history.best_so_far) >= 0)


def test_a_pool_runs_plans_with_fixed_draws():
    import pandas as pd

    from acdesign.mission.monte_carlo import MonteCarloPool

    draws = pd.DataFrame(dict(u_polar=[-1.0, 1.0], u_propulsion=[-1.0, 1.0], u_solar=[-1.0, 1.0], member=[0, 0]))
    with MonteCarloPool(spread_model(), BATTERY, env(), SimSettings(airspeed=15, dt=2.0), workers=1) as pool:
        a = pool.run(LEGS, draws=draws)
        b = pool.run(LEGS[:3] + LEGS[-1:], draws=draws)  # a shorter plan in the same pool
    assert list(a.samples.draw) == [0, 1]
    assert a.samples.energy_battery_wh[0] < a.samples.energy_battery_wh[1]  # low end, high end
    assert b.samples.duration_min[1] < a.samples.duration_min[1]
