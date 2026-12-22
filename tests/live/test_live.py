"""The live tool, on the SITL telemetry log in the FlightData submodule
(packages/FlightData/test/data/sitl_short.tlog: three minutes of the SITL
mission at 4000 m, at Mission Planner's usual telemetry rates)."""

import json
import sys
import time
from pathlib import Path

import numpy as np
import pandas as pd
import pytest
from pytest import approx

pytest.importorskip("pvlib")
pytest.importorskip("flightdata")

from acdesign.flightlog import LogSetup, flight_state  # noqa: E402
from acdesign.live import Aircraft, LiveMonitor, Replay, bin_telemetry, find_leg, residual  # noqa: E402
from acdesign.live.monitor import initial_soc  # noqa: E402
from acdesign.live.predict import best_airspeeds, loiter_done  # noqa: E402
from acdesign.mission.battery import Battery  # noqa: E402
from acdesign.mission.simulator import SimSettings  # noqa: E402
from acdesign.mission.waypoints import Goto, Loiter, SetSpeed, read_waypoints  # noqa: E402
from acdesign.performance.model import PerformanceModel  # noqa: E402

ROOT = Path(__file__).parents[2]
TLOG = ROOT / "packages" / "FlightData" / "test" / "data" / "sitl_short.tlog"
SITL = ROOT / "examples" / "sitl"
pytestmark = pytest.mark.skipif(not TLOG.exists(), reason="the FlightData submodule is not checked out")


@pytest.fixture(scope="module")
def replayed():
    return Replay.from_tlog(TLOG, speed=None).run_all()


@pytest.fixture(scope="module")
def aircraft():
    return Aircraft(PerformanceModel.load(SITL / "sitl_plane_model.json"), Battery(3, 5.0, 0.0145, reserve=0.2),
                    mission=read_waypoints(SITL / "sitl_mission.waypoints"))  # fmt: skip


def test_telemetry_goes_through_flight_state(replayed):
    s = flight_state(replayed.flight(), LogSetup(), rate=5, name="tlog")
    fly = s[s.alt > 4250]
    assert fly.rho.median() == approx(0.79, abs=0.02)  # ISA from SCALED_PRESSURE at 4300 m
    assert fly.tas.median() == approx(fly.eas.median() * np.sqrt(1.225 / fly.rho.median()), rel=0.01)
    assert s.energy_used.iloc[-1] > 1 and s.throttle.max() > 50 and set(s["mode"].unique()) >= {10}
    assert s.mission_item.max() >= 3


def test_a_log_as_telemetry_gives_the_same_flight(replayed):
    """bin_telemetry turns a log's Flight back into telemetry: here the
    telemetry's own Flight, wrapped as a log, comes back the same."""
    fl = replayed.flight()
    rec = replayed.record
    m = rec.mission.rename(columns=dict(seq="CNum", command="CId", frame="Frame", param1="Prm1", param2="Prm2",
                                        param3="Prm3", param4="Prm4", lat="Lat", lon="Lng", alt="Alt"))  # fmt: skip
    log = type("Log", (), dict(flight=lambda self: fl, params=rec.parameter_values, mission=m,
                               instance=lambda self, *a: (_ for _ in ()).throw(KeyError("GPS"))))()  # fmt: skip
    again = Replay(bin_telemetry(log), speed=None).run_all()
    a = flight_state(again.flight(), LogSetup(), rate=5, name="again")
    b = flight_state(fl, LogSetup(), rate=5, name="tlog")
    mm = pd.merge_asof(a, b, on="t", direction="nearest", tolerance=0.11, suffixes=("_a", "_b")).dropna(subset=["alt_b"])
    assert len(mm) > 500
    for c, tol in (("alt", 1.0), ("tas", 0.5), ("rho", 1e-3), ("power_prop", 5.0), ("wind_e", 0.2)):
        assert np.sqrt(np.nanmean((mm[f"{c}_a"] - mm[f"{c}_b"]) ** 2)) < tol, c
    assert again.record.mission_complete and len(again.record.parameter_values) == len(rec.parameter_values)


def test_find_leg_takes_the_pass_over_a_repeated_item():
    legs = [SetSpeed(15, 2), Goto(0, 100, 0, 3), Goto(100, 100, 0, 4), Goto(0, 100, 0, 3), Goto(100, 100, 0, 4)]
    state = pd.DataFrame(dict(mission_item=[3, 3, 4, 4, 3, 3]))
    assert find_leg(legs, 3, state) == 3  # second time round
    assert find_leg(legs, 4, state.iloc[:4]) == 2
    assert find_leg(legs, 2, state) == 1  # a DO item: the next leg


def test_loiter_done_counts_turns_on_the_circle():
    t = np.arange(0, 100, 0.2)
    leg = Loiter(0.0, 0.0, 4000.0, 100.0, turns=3)
    rho = 1.225 * np.ones_like(t)
    ang = np.where(t < 10, 0, (t - 10) * 2 * np.pi / 40)  # 10 s getting there, then 40 s a turn
    r = np.where(t < 10, 300 - 20 * t, 100)
    run = pd.DataFrame(dict(t=t, rho=rho))
    turns, secs = loiter_done(leg, run, r * np.sin(ang), r * np.cos(ang), SimSettings())
    assert turns == approx(90 / 40, abs=0.05) and secs == approx(90, abs=1.5)  # on the circle from 25 m out


def test_best_airspeed_is_faster_into_the_wind(aircraft):
    m = aircraft.model
    calm = best_airspeeds(m, 0.8, 260.0, None, 0.0, 0.0, {"leg": 0.0})
    into = best_airspeeds(m, 0.8, 260.0, None, 0.0, -8.0, {"leg": 0.0})  # wind from the north, flying north
    down = best_airspeeds(m, 0.8, 260.0, None, 0.0, 8.0, {"leg": 0.0})
    assert down["leg_eas"] <= calm["leg_eas"] < into["leg_eas"]
    assert calm["endurance_eas"] <= calm["leg_eas"]


def test_the_residual_alarms_on_a_drift():
    t = np.arange(0, 900, 0.2)
    rep = pd.DataFrame(dict(t=t, load_low=90.0, load_likely=100.0, load_high=112.0, solar_likely=0.0, power_solar=0.0))
    ok = residual(rep.assign(power_prop=103.0))
    assert ok["ready"] and not ok["alarm"] and ok["flight"]["ratio"] == approx(1.03)
    bad = residual(rep.assign(power_prop=np.where(t > 400, 130.0, 100.0)))
    assert bad["alarm"] and "above the model's high end" in bad["status"]


def test_the_monitor_estimates_and_predicts_the_rest_of_the_mission(replayed, aircraft):
    mon = LiveMonitor(replayed, aircraft)
    lt = mon.update()
    est = lt["estimate"]
    assert est["airborne"] and est["mode"] == "AUTO" and est["height"] > 250
    assert est["wind_speed"] == approx(5.0, abs=0.7) and est["wind_from"] == approx(270, abs=10)
    assert 0 < est["soc_count"] < 1 and est["energy_net"] == approx(est["energy_load"])
    t = time.perf_counter()
    pred = mon.predict()
    assert time.perf_counter() - t < 5
    s = pred.summary.set_index("end")
    assert "from item" in pred.plan and set(s.index) >= {"low", "likely", "high"}
    assert (s.reason == "mission complete").all()
    assert s.loc["likely", "soc_end"] < est["soc_count"]
    assert s.loc["low", "energy_battery_wh"] <= s.loc["likely", "energy_battery_wh"] <= s.loc["high", "energy_battery_wh"]
    # SITL's whole mission is about 15 minutes; three are flown
    assert 8 < s.loc["likely", "minutes_left"] < 16


def _tlog_after(seconds: float) -> Replay:
    """The test tlog from `seconds` in: the tool started in flight."""
    r = Replay.from_tlog(TLOG, speed=None)
    t0 = r.t0
    r.messages = [m for m in r.messages if m.arrival >= t0 + seconds]
    return r.run_all()


def test_started_in_flight_the_battery_counts_from_then(replayed, aircraft):
    """The battery monitors count from boot, the state of charge at the start is
    read from the voltage when the tool starts: what was drawn before is not
    taken off twice."""
    whole = LiveMonitor(replayed, aircraft).update()
    mon = LiveMonitor(_tlog_after(120), aircraft)
    lt = mon.update()
    first, last = lt["state"].energy_used.dropna().iloc[[0, -1]]
    assert first > 1  # Wh, before the tool started
    assert lt["estimate"]["energy_load"] == approx(last - first)
    assert lt["soc_series"].soc.iloc[0] == approx(mon.soc0, abs=1e-3)
    assert lt["estimate"]["energy_load"] < whole["estimate"]["energy_load"] - 1


def test_started_under_load_the_charge_is_from_the_voltage_not_full():
    b = Battery(4, 10.0, 0.02)
    i = 9.0  # A, all through the record
    v = float(b.open_circuit(0.5)) - i * b.resistance
    state = pd.DataFrame(dict(t=np.arange(100) / 5, voltage=v))
    assert initial_soc(state, b, np.full(100, i)) == approx(0.5, abs=0.01)
    flat = Battery(4, 10.0, 0.02, ocv=(np.array([0.0, 1.0]), np.array([4.2, 4.2])))
    assert initial_soc(state, flat, np.full(100, i)) == 1.0


def test_a_reboot_starts_the_monitor_again(aircraft):
    """After a reboot the vehicle's clock starts from zero: the sun's time base
    and the starting charge are the new record's."""
    src = _tlog_after(120)
    mon = LiveMonitor(src, aircraft)
    mon.update()
    assert mon.predict() is not None
    env, t_env0 = mon.env, mon._t_env0
    early = Replay.from_tlog(TLOG, speed=None)
    early.feed_until(early.t0 + 60)  # the same vehicle, its clock two minutes back
    mon.source = early
    lt = mon.update()
    assert mon.env is not env and mon._t_env0 < t_env0 and lt["prediction"] is None
    assert mon._t_env0 == approx(float(lt["state"].t.iloc[0]))
    assert lt["calibration"] is not None and lt["estimate"]["soc_count"] <= mon.soc0


def test_a_prediction_that_finishes_during_an_update_is_kept(replayed, aircraft, monkeypatch):
    from acdesign.live import monitor

    mon = LiveMonitor(replayed, aircraft)
    mon.update()
    bins = monitor.performance_bins

    def slow_bins(*a, **k):
        mon.predict()  # the other thread, in the middle of this pass
        return bins(*a, **k)

    monkeypatch.setattr(monitor, "performance_bins", slow_bins)
    assert mon.update()["prediction"] is not None


def test_an_aircraft_file(tmp_path):
    f = tmp_path / "ac.json"
    f.write_text(json.dumps(dict(model=str(SITL / "sitl_plane_model.json"), waypoints=str(SITL / "sitl_mission.waypoints"),
                                 battery=dict(cells=3, capacity=5.0, resistance=0.0145, chemistry="flat", voltage=4.2),
                                 propulsion_batteries=[0], airspeed_scale=1.02)))  # fmt: skip
    ac = Aircraft.from_json(f)
    assert ac.battery.open_circuit(0.1) == approx(12.6) and ac.setup.airspeed_scale == 1.02
    assert ac.mission is not None and len(ac.mission.items) == 12


def _synthetic_state(model, V, rho, T, seconds, sink=0.0, power=0.0, throttle=0.0, t0=0.0):
    t = t0 + np.arange(0, seconds, 0.2)
    return pd.DataFrame(dict(t=t, tas=V, rho=rho, temperature=T, alt=1000.0 - sink * (t - t0), vz=-sink, roll=0.0,
                             power_prop=power, throttle=throttle))  # fmt: skip


def test_bins_measure_drag_in_glides_and_efficiency_when_powered():
    """A glide at the model's sink rate gives the polar's CD; level flight at
    the model's power gives its CD and efficiency; 20 % more power reads as
    20 % lower efficiency and more apparent drag."""
    from acdesign.live.bins import performance_bins, recent, rolling

    model = PerformanceModel.load(SITL / "sitl_plane_model.json")
    V, rho, T = 20.0, 0.8, 262.0
    sink = float(model.sink_rate(V, rho, T))
    p_level = float(model.operate(V, rho, T)["power"])
    state = pd.concat([_synthetic_state(model, V, rho, T, 60, sink=sink),
                       _synthetic_state(model, V, rho, T, 120, power=p_level, throttle=50, t0=60),
                       _synthetic_state(model, V, rho, T, 120, power=1.2 * p_level, throttle=55, t0=180)],
                      ignore_index=True)  # fmt: skip
    b = performance_bins(model, state)
    assert set(b.kind) == {"glide", "powered"} and b.cl_in_range.all()
    glide, level, more = b[b.kind == "glide"], b[(b.kind == "powered") & (b.t < 180)], b[b.t > 180]
    assert (glide.cd / glide.cd_likely).to_numpy() == approx(1.0, abs=0.01)
    assert glide.eta.isna().all()
    assert (level.cd / level.cd_likely).to_numpy() == approx(1.0, abs=0.01)
    assert (level.eta / level.eta_likely).to_numpy() == approx(1.0, abs=0.01)
    assert (more.eta / more.eta_likely).to_numpy() == approx(1 / 1.2, abs=0.01)
    assert (more.cd > 1.05 * more.cd_likely).all()
    assert recent(b, 60)["eta"] == approx(1 / 1.2, abs=0.01) and np.isnan(recent(b, 60)["drag_glide"])
    assert rolling(b, "eta", 60).dropna().iloc[-1] == approx(more.eta.iloc[-1], rel=0.01)


def test_the_dashboard_builds(replayed, aircraft):
    pytest.importorskip("dash")
    from acdesign.live.app import best_card, figures, make_app, mission_card

    mon = LiveMonitor(replayed, aircraft)
    lt = mon.update()
    assert lt["bins"] is not None and len(lt["bins"]) > 5 and lt["soc_series"].mah.iloc[-1] > 0
    mon.predict()
    figs = figures(mon.latest)
    assert set(figs) == {"drag", "propulsion", "energy"}
    assert figs["energy"].layout.meta["title"] and len(figs["drag"].data) >= 4
    best = mon.latest["prediction"].best
    assert "leg_item" in best and best["leg_distance"] > 0
    assert len(best_card(mon.latest)) >= 3 and len(mission_card(mon.latest)) >= 3
    app = make_app(mon)
    assert app.layout is not None


if __name__ == "__main__":  # pragma: no cover
    sys.exit(pytest.main([__file__, "-q"]))
