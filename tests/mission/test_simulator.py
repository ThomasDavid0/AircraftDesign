import time

import numpy as np
import pytest
from pytest import approx

from acdesign.mission.battery import Battery
from acdesign.mission.environment import MissionEnvironment, Site, WindProfile
from acdesign.mission.simulator import SimSettings, Simulator
from acdesign.mission.waypoints import Goto, Land, Loiter, SetSpeed, Takeoff
from acdesign.performance.model import MomentumPropulsion, PerformanceModel, QuadraticPolar
from acdesign.performance.solar import SolarArray

pytest.importorskip("pvlib")

SITE = Site(-23.0, -67.8, 4000.0, "America/Santiago", "altiplano")
POLAR = QuadraticPolar(0.021, 0.012)
PROP = MomentumPropulsion(2, 0.3, 0.6, idle_power=40.0, off_power=12.0, max_power=600.0)


def model(solar=True) -> PerformanceModel:
    ends = ("low", "likely", "high")
    sol = SolarArray.flat(0.85, {"low": 0.16, "likely": 0.15, "high": 0.13}) if solar else None
    return PerformanceModel("test", 4.5, 1.28, 0.26, 1.1, {e: POLAR for e in ends}, {e: PROP for e in ends}, solar=sol)


def env(wind=None, solar=True, start="2027-02-10 11:00"):
    return MissionEnvironment(SITE, SITE.time(start), 3 * 3600, wind=wind or WindProfile.calm(), solar=solar)


BATTERY = Battery(4, 10.0, 0.03, reserve=0.2)
LEGS = [
    Takeoff(4200.0),
    SetSpeed(16.0),
    Goto(0.0, 2000.0, 4300.0),
    Goto(2000.0, 2000.0, 4300.0),
    Loiter(2000.0, 0.0, 4300.0, 100.0, turns=3),
    Goto(0.0, 0.0, 4100.0),
    Land(0.0, 0.0),
]


def test_a_mission_is_flown_and_landed():
    t0 = time.perf_counter()
    r = Simulator(model(), BATTERY, env(), SimSettings(airspeed=15)).run(LEGS)
    assert time.perf_counter() - t0 < 10
    d = r.data
    assert r.reason == "mission complete"
    assert d.h.max() == approx(4300, abs=5) and d.height.iloc[-1] == approx(0, abs=2)
    assert d.leg_kind.iloc[0] == "Takeoff" and d.leg_kind.iloc[-1] == "Land"
    # loiter: 3 turns at 100 m radius
    lo = d[(d.leg_kind == "Loiter") & (d.t > d[d.leg_kind == "Loiter"].t.min() + 60)]
    rad = np.hypot(lo.x - 2000, lo.y)
    assert rad.median() == approx(100 * 1.225 / lo.rho.median(), rel=0.1)  # scaled by EAS2TAS^2, as ArduPlane does
    lo_all = d[d.leg_kind == "Loiter"]
    assert lo_all.airspeed.to_numpy() == approx(16 * np.sqrt(1.225 / lo_all.rho.to_numpy()))  # EAS commanded
    # energy: load and solar add up to the battery's
    last = d.iloc[-1]
    assert last.energy_battery == approx(last.energy_load - last.energy_solar, rel=0.02)
    assert last.energy_solar > 0 and last.soc < 1


def test_solar_power_varies_around_a_loiter():
    r = Simulator(model(), BATTERY, env(start="2027-02-10 08:30"), SimSettings()).run(LEGS)  # low morning sun
    lo = r.data[r.data.leg_kind == "Loiter"]
    assert lo.power_solar.max() / lo.power_solar.min() > 1.3


def test_wind_crab_and_ground_speed():
    w = WindProfile.uniform(8.0, 270.0)  # westerly: blows towards the east
    r = Simulator(model(False), BATTERY, env(w, solar=False), SimSettings(airspeed=15)).run(LEGS[:3])
    leg = r.data[(r.data.leg_kind == "Goto") & (r.data.y > 1000)]
    # the line runs from where the climb ended to the waypoint (as ArduPilot does)
    x0, y0 = r.data[r.data.leg_kind == "Goto"].iloc[0][["x", "y"]]
    on_line = x0 * (2000 - leg.y) / (2000 - y0)
    assert (leg.x - on_line).abs().max() < 2 and abs(leg.x.iloc[-1]) < 3
    V = leg.airspeed.median()
    assert V == approx(16 * np.sqrt(1.225 / leg.rho.median()))
    assert np.degrees(np.median(leg.yaw)) == approx(360 - np.degrees(np.arcsin(8 / V)), abs=3)
    assert leg.ground_speed.median() == approx(np.sqrt(V**2 - 8**2), abs=0.3)


def test_climb_is_limited_by_power():
    weak = model(False)
    weak.propulsion = {e: MomentumPropulsion(2, 0.3, 0.6, 40.0, 12.0, max_power=200.0) for e in weak.propulsion}
    r = Simulator(weak, BATTERY, env(solar=False), SimSettings(climb_max=5)).run(LEGS[:1])
    assert r.data.climb_limited.all() and 0 < r.data.climb.median() < 5


def test_unlimited_loiter_ends_with_the_reserve_and_flightdata_outputs():
    pytest.importorskip("flightdata")
    small = Battery(4, 1.0, 0.05, reserve=0.3)
    legs = [Takeoff(4100.0), Loiter(0.0, 0.0, 4100.0, 80.0), Land(0.0, 0.0)]
    r = Simulator(model(False), small, env(solar=False), SimSettings(dt=2.0)).run(legs)
    assert r.reason == "mission complete"
    assert r.data.soc.iloc[-1] == approx(0.3, abs=0.05)
    st, en = r.state(), r.environment()
    assert len(st) == len(r.data) == len(en)
    assert st.pos.z[-1] == approx(0, abs=3)
    assert np.linalg.norm(st.vel.data, axis=1) == approx(r.data.airspeed.to_numpy(), rel=0.05)


def test_a_run_started_in_the_air_flies_the_rest_and_matches_the_whole():
    """Started from the state of a whole run partway along a leg, the rest of the
    run takes about the same time and energy as the whole run's rest."""
    sim = Simulator(model(solar=False), BATTERY, env(solar=False), SimSettings(airspeed=15))
    whole = sim.run(LEGS).data
    k = whole.index[(whole.leg == 3)][20]  # partway along the second Goto
    r = whole.loc[k]
    start = dict(t=r.t, x=r.x, y=r.y, h=r.h, psi=r.yaw, V=r.airspeed, soc=r.soc, leg=3, prev_xy=(0.0, 2000.0))
    rest = sim.run(LEGS, start=start)
    assert rest.data.t.iloc[0] == approx(r.t)
    assert rest.reason == "mission complete" and rest.data.leg_kind.iloc[-1] == "Land"
    assert rest.data.airspeed.iloc[5] == approx(whole.loc[k + 5].airspeed, rel=0.01)  # SetSpeed before the start
    assert rest.summary["duration"] == approx(whole.t.iloc[-1] - r.t, rel=0.03)
    assert rest.data.soc.iloc[-1] == approx(whole.soc.iloc[-1], abs=0.005)
    scaled = Simulator(sim.model, BATTERY, sim.env, sim.s, power_scale=1.2).run(LEGS, start=start)
    assert scaled.data.energy_load.iloc[-1] == approx(1.2 * rest.data.energy_load.iloc[-1], rel=0.02)


def test_flying_past_the_tabulated_sun_warns():
    from loguru import logger

    said = []
    sink = logger.add(lambda m: said.append(str(m)), level="WARNING")
    try:
        short = MissionEnvironment(SITE, SITE.time("2027-02-10 11:00"), 120.0)
        Simulator(model(), BATTERY, short, SimSettings()).run(LEGS)
        assert any("the sun is tabulated" in m for m in said)
        said.clear()
        Simulator(model(), BATTERY, env(), SimSettings()).run(LEGS)
        assert not said
    finally:
        logger.remove(sink)


def test_the_older_bank_limit_and_the_default_airspeed():
    assert SimSettings.from_params({"LIM_ROLL_CD": 3000}).max_bank == approx(np.radians(30))
    legs = [SetSpeed(18.0), Goto(0.0, 1500.0, 4200.0), SetSpeed(None), Goto(0.0, 4000.0, 4200.0)]
    d = Simulator(model(False), BATTERY, env(solar=False), SimSettings(airspeed=14.0)).run(legs).data
    eas = d.airspeed * np.sqrt(d.rho / 1.225)
    assert eas[d.leg == 1].max() == approx(18.0, abs=0.1) and eas.iloc[-1] == approx(14.0, abs=0.1)
