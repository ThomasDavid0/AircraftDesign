"""The live tool, on the SITL telemetry log in the FlightData submodule
(packages/FlightData/test/data/sitl_short.tlog: three minutes of the SITL
mission at 4000 m, at Mission Planner's usual telemetry rates)."""

import json
import sys
import threading
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pandas as pd
import pytest
from pytest import approx

pytest.importorskip("pvlib")
pytest.importorskip("flightdata")

from flightdata.flight.mavlink import tlog_bytes  # noqa: E402

from acdesign.flightlog import LogSetup, flight_state  # noqa: E402
from acdesign.live import Aircraft, LiveMonitor, Replay, bin_telemetry, find_leg, residual  # noqa: E402
from acdesign.live.monitor import initial_soc, soc_counted, soc_disagreement  # noqa: E402
from acdesign.live.sources import _live_record, _resumed_record, tlog_records  # noqa: E402
from acdesign.live.predict import best_airspeeds, loiter_done  # noqa: E402
from acdesign.mission.battery import Battery  # noqa: E402
from acdesign.mission.environment import WindProfile  # noqa: E402
from acdesign.mission.replay import monitor_faults  # noqa: E402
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
    assert any("autopilot restarted" in a for a in lt["alarms"])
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


def _without_wind(replayed, how, after=0.0):
    """The replayed flight with its WIND taken out `after` s into it: "missing"
    (not sent), or "zero" (what ArduPilot sends while it has no estimate)."""
    fl = replayed.flight()  # a new Flight each time
    late = fl.data.time_flight >= fl.data.time_flight.iloc[0] + after
    fl.data.loc[late, ["wind_N", "wind_E"]] = np.nan if how == "missing" else 0.0
    return fl


def _predicted(replayed, aircraft, flight, forecast_wind=None):
    """A monitor with one prediction of `flight`, with an optional forecast."""
    mon = LiveMonitor(SimpleNamespace(record=replayed.record, flight=lambda: flight, name="test"), aircraft)
    mon.update()
    if forecast_wind is not None:
        mon.fc = dict(wind=forecast_wind, cloud=lambda t: np.ones_like(t), duration=12 * 3600.0, describe="a forecast",
                      air=dict(temperature_offset=0.0, sea_level_pressure=101325.0))  # fmt: skip
    mon.predict()
    return mon


def _expected_best(mon, wind_e, wind_n):
    """The best airspeed along the leg in this wind, in the prediction's air."""
    est, b = mon.latest["estimate"], mon.latest["prediction"].best
    leg = next(x for x in mon.mission().legs(80.0, 100.0) if x.item == b["leg_item"] and not isinstance(x, SetSpeed))
    air = mon.env.at(0.0, est["alt"])
    course = float(np.arctan2(leg.x - est["x"], leg.y - est["y"]))
    return best_airspeeds(mon.ac.model, air["rho"], air["T"], None, wind_e, wind_n, {"leg": course})


@pytest.mark.parametrize("how", ["missing", "zero"])
def test_no_wind_estimate_is_warned_of_and_taken_as_calm(replayed, aircraft, how):
    mon = _predicted(replayed, aircraft, _without_wind(replayed, how))
    assert np.isnan(mon.latest["estimate"]["wind_speed"])
    pred = mon.latest["prediction"]
    assert [a for a in pred.alarms if "wind" in a] == [
        "no wind estimate from the aircraft: the best airspeeds and the prediction are in calm air"]  # fmt: skip
    assert pred.wind == pred.best["wind"] == "calm air"
    assert pred.best["leg_ground"] == approx(_expected_best(mon, 0.0, 0.0)["leg_ground"])
    assert any("wind" in a for a in mon.update()["alarms"])  # along the top of the page


@pytest.mark.parametrize("how", ["missing", "zero"])
def test_no_wind_estimate_uses_the_forecast_wind(replayed, aircraft, how):
    wind = WindProfile.uniform(9.0, 180.0)
    mon = _predicted(replayed, aircraft, _without_wind(replayed, how), wind)
    pred = mon.latest["prediction"]
    assert [a for a in pred.alarms if "wind" in a] == [
        "no wind estimate from the aircraft: the best airspeeds and the prediction are in the forecast wind"]  # fmt: skip
    assert pred.wind == pred.best["wind"] == "the forecast wind"
    assert pred.best["leg_ground"] == approx(_expected_best(mon, 0.0, 9.0)["leg_ground"])
    # the whole prediction is in the forecast's wind, not one pulled towards a zero from the aircraft
    calm = _predicted(replayed, aircraft, _without_wind(replayed, "missing")).latest["prediction"]
    windy = _predicted(replayed, aircraft, _without_wind(replayed, "missing"), wind).latest["prediction"]
    assert pred.summary.minutes_left.to_numpy() == approx(windy.summary.minutes_left.to_numpy())
    assert pred.summary.minutes_left[0] != approx(calm.summary.minutes_left[0], rel=1e-3)


def test_a_lost_wind_estimate_keeps_the_last_one(replayed, aircraft):
    """The best airspeeds go on in the simulator's wind, warned of after WIND_GAP."""
    t = replayed.flight().data.time_flight
    length = t.iloc[-1] - t.iloc[0]
    for gap, warned in ((5.0, False), (60.0, True)):
        mon = _predicted(replayed, aircraft, _without_wind(replayed, "missing", after=length - gap))
        assert np.isnan(mon.latest["estimate"]["wind_speed"])
        pred = mon.latest["prediction"]
        alarms = [a for a in pred.alarms if "wind" in a]
        assert len(alarms) == warned and bool(pred.wind) == warned
        if warned:
            assert "the aircraft's wind of the last ten minutes" in alarms[0]
        assert pred.best["leg_ground"] != approx(_expected_best(mon, 0.0, 0.0)["leg_ground"], rel=1e-3)


def test_a_measured_wind_is_used_without_a_warning(replayed, aircraft):
    for forecast in (None, WindProfile.uniform(9.0, 180.0)):
        mon = _predicted(replayed, aircraft, replayed.flight(), forecast)
        est, pred = mon.latest["estimate"], mon.latest["prediction"]
        assert not [a for a in pred.alarms if "wind" in a] and pred.wind == pred.best["wind"] == ""
        assert pred.best["leg_ground"] == approx(_expected_best(mon, est["wind_e"], est["wind_n"])["leg_ground"])


def test_the_cards_say_when_the_wind_is_not_measured(replayed, aircraft):
    pytest.importorskip("dash")
    from acdesign.live.app import best_card, mission_card, text_summary

    calm = _predicted(replayed, aircraft, _without_wind(replayed, "zero")).latest
    measured = _predicted(replayed, aircraft, replayed.flight()).latest
    for card in (best_card, mission_card):
        assert "no wind estimate now: in calm air" in str(card(calm))
        assert "no wind estimate" not in str(card(measured))
    assert "wind not measured" in text_summary(calm) and "wind not measured" not in text_summary(measured)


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


def test_the_alarms_and_the_page_go_by_the_measured_power(replayed, aircraft, monkeypatch):
    """An aircraft drawing 2.5 times its model's power: the likely end lands with a margin, the aircraft won't."""
    pytest.importorskip("dash")
    from acdesign.live import monitor
    from acdesign.live.app import mission_card

    mon = LiveMonitor(replayed, aircraft)
    mon.update()
    s = mon.predict().summary.set_index("end")
    used = s.loc["likely", "energy_battery_wh"]
    aircraft_ = Aircraft(aircraft.model, aircraft.battery, mission=aircraft.mission)
    aircraft_.battery = Battery(3, 5.0, 0.0145, reserve=0.0)
    left = aircraft_.battery.energy_between(0, mon.latest["estimate"]["soc_count"])
    mon = LiveMonitor(replayed, aircraft_)
    real = monitor.residual
    ratio = 1.3 * left / used
    monkeypatch.setattr(monitor, "residual", lambda rep, lim: real(rep, lim) | dict(flight=dict(ratio=ratio, seconds=400.0)))
    mon.update()
    pred = mon.predict()
    s = pred.summary.set_index("end")
    assert pred.basis == "measured" and s.loc["likely", "margin_wh"] > 0
    assert s.loc["measured", "reason"] == "battery empty"
    assert pred.track.soc.iloc[-1] < pred.track_likely.soc.iloc[-1]
    assert any("point of no return" in a or "below the reserve at the power measured" in a for a in pred.alarms)
    assert "at the power measured so far" in str(mission_card(mon.latest))


def test_on_the_ground_the_mission_is_predicted_from_now(replayed, aircraft, monkeypatch):
    """Not from when the tool was started: the sun and the forecast have moved on."""
    from acdesign.live import predict

    mon = LiveMonitor(replayed, aircraft)
    mon.update()
    mon._t_env0 -= 3600.0  # as if started an hour earlier
    mon.latest["estimate"]["airborne"] = False
    seen, run = [], predict.Simulator.run
    monkeypatch.setattr(predict.Simulator, "run", lambda self, *a, **k: seen.append(k["t0"]) or run(self, *a, **k))
    mon.predict()
    assert min(seen) > 3600


def test_the_charge_count_is_the_simulators_battery():
    """Drawn, then charged past full, then drawn: the count follows Battery.step, not the energy at the terminals."""
    b = Battery(8, 16.2, 0.03, reserve=0.3)
    load = np.r_[np.full(3000, 400.0), np.full(9000, 50.0), np.full(3000, 400.0)]
    solar = np.r_[np.zeros(3000), np.full(9000, 350.0), np.zeros(3000)]
    soc, volts, true = 1.0, [], []
    for p in load - solar:
        r = b.step(soc, p, 1.0)
        soc = float(r["soc"])
        volts.append(float(r["voltage"]))
        true.append(soc)
    state = pd.DataFrame(dict(t=np.arange(len(load), dtype=float), voltage=volts, power_solar=solar,
                              energy_used=np.cumsum(load) / 3600))  # fmt: skip
    assert max(true[3000:]) == 1.0  # it filled up
    assert soc_counted(state, b, 1.0) == approx(np.array(true), abs=2e-3)


def test_a_pack_with_less_in_it_than_said_is_an_alarm():
    b = Battery(8, 16.2, 0.03)
    assert soc_disagreement(dict(soc_count=0.6, soc_voltage=0.55), b) == ""
    assert "too hopeful" in soc_disagreement(dict(soc_count=0.6, soc_voltage=0.4), b)
    assert soc_disagreement(dict(soc_count=0.4, soc_voltage=0.6), b) == ""


def test_a_lost_link_is_an_alarm(replayed, aircraft):
    src = SimpleNamespace(record=replayed.record, flight=replayed.flight, name="test", last_message_age=45.0)
    assert any("no telemetry for 45 s" in a for a in LiveMonitor(src, aircraft).update()["alarms"])
    src.last_message_age = 1.0
    assert not any("no telemetry" in a for a in LiveMonitor(src, aircraft).update()["alarms"])


def test_no_model_power_is_an_alarm_not_a_ratio():
    """Outside the model's range it gives NaN: the residual must not divide by what is left."""
    t = np.arange(0, 900, 0.2)
    rep = pd.DataFrame(dict(t=t, load_low=90.0, load_likely=100.0, load_high=112.0, solar_likely=0.0, power_solar=0.0,
                            power_prop=100.0))  # fmt: skip
    cols = ["load_low", "load_likely", "load_high"]
    some = rep.copy()
    some.loc[some.t < 200, cols] = np.nan
    assert residual(some)["flight"]["ratio"] == approx(1.0)
    rep.loc[rep.t > 100, cols] = np.nan
    r = residual(rep)
    assert r["alarm"] and not r["ready"] and "no power" in r["status"]


def test_best_airspeeds_keep_the_test_cards_margin_over_the_stall(aircraft):
    b = best_airspeeds(aircraft.model, 1.2, 285.0, None, 0.0, 0.0, {"leg": 0.0})
    assert b["endurance_eas"] >= 1.25 * b["stall_eas"] - 1e-9


def _without_monitor(flight, i):
    """The flight without battery monitor i."""
    d = flight.data.copy()
    d = d.drop(columns=[c for c in d if c.startswith("battery_") and c.endswith(f"_{i}")])
    return SimpleNamespace(data=d)


@pytest.fixture(scope="module")
def with_solar(replayed):
    """The SITL flight with a second battery monitor, reading 40 W."""
    d = replayed.flight().data.copy()
    d["battery_voltage_1"], d["battery_current_1"] = d.battery_voltage, 40.0 / d.battery_voltage
    return SimpleNamespace(data=d)


def _source(flight, replayed):
    return SimpleNamespace(flight=lambda: flight, record=replayed.record, name="made up", last_message_age=0.0)


def test_a_missing_solar_monitor_does_not_stop_the_page(replayed, aircraft, with_solar):
    """In flight the rest of the page is still wanted, with an alarm that says what is missing."""
    ac = replace(aircraft, setup=LogSetup((0,), (1,)))
    whole = LiveMonitor(_source(with_solar, replayed), ac).update()
    assert whole["estimate"]["power_solar"] == approx(40, rel=0.01)
    assert not [a for a in whole["alarms"] if "solar battery monitor" in a]
    mon = LiveMonitor(_source(_without_monitor(with_solar, 1), replayed), ac)
    lt = mon.update()
    assert lt["status"] == "ok" and lt["estimate"]["soc_count"] < whole["estimate"]["soc_count"]
    assert any("solar battery monitor 1 (BATT2_MONITOR)" in a for a in lt["alarms"])
    assert mon.predict().cloud == 1.0  # not a black sky


def test_an_error_goes_when_it_is_over(replayed, aircraft):
    """A propulsion monitor that is missing is an error that names it; the page
    drops the error once it is there."""
    mon = LiveMonitor(_source(replayed.flight(), replayed), replace(aircraft, setup=LogSetup((3,))))
    mon.update_every = 0.02
    th = threading.Thread(target=mon._loop, args=(0.02, mon.update), daemon=True)
    th.start()
    end = time.monotonic() + 20
    while not mon.latest["errors"] and time.monotonic() < end:
        time.sleep(0.02)
    assert "battery monitor 3 (BATT4_MONITOR)" in mon.latest["errors"][0] and "with data are 0 (BATT_MONITOR)" in mon.latest["errors"][0]
    mon.ac = aircraft
    while mon.latest["errors"] and time.monotonic() < end:
        time.sleep(0.02)
    mon._stop.set()
    th.join(10)
    assert mon.latest["errors"] == [] and mon.latest["status"] == "ok"


def test_monitors_the_wrong_way_round_are_told_apart():
    n = 600
    load = np.where(np.arange(n) < 60, 1.5, 0.9444)  # a climb, then level: mean 1
    rep = pd.DataFrame(dict(t=np.arange(n) / 5, motor_off=False, power_prop=150.0 * load, power_solar=90.0, load_likely=100.0 * load,
                            solar_likely=95.0))  # fmt: skip
    assert monitor_faults(rep) == []  # half as much power again as the model is the aircraft's, not the monitors'
    swapped = rep.rename(columns=dict(power_prop="power_solar", power_solar="power_prop"))
    assert "wrong way round" not in "".join(monitor_faults(swapped.assign(solar_likely=130.0)))  # too alike to tell
    swapped["solar_likely"] = 30.0
    swapped["power_prop"] = 30.0
    assert "wrong way round" in monitor_faults(swapped)[0]
    # a draggy aircraft under a cloudy sky: the levels fit the other way round, the climb does not
    cloudy = rep.assign(power_prop=100.0 * load, load_likely=60.0 * load, power_solar=60.0, solar_likely=120.0)
    assert monitor_faults(cloudy) == []
    assert "counts backwards" in monitor_faults(rep.assign(power_solar=-90.0))[0]
    assert "not measuring" in monitor_faults(rep.assign(power_solar=0.0))[0]
    assert monitor_faults(rep.assign(power_solar=0.0), solar_measured=False) == []
    assert monitor_faults(rep.assign(motor_off=True)) == []


def _tlog_part(path, t0: float, t1: float, shift: float, mode="ab"):
    """Write the SITL telemetry between two times to a file, its arrival times moved."""
    src = Replay.from_tlog(TLOG, speed=None)
    with open(path, mode) as f:
        for m in src.messages:
            if t0 <= m.arrival - src.t0 < t1:
                f.write(tlog_bytes(m.msg, m.arrival + shift))
    return src


def test_a_restarted_tool_goes_on_from_its_recording(tmp_path):
    """Restarted in flight with the same --record file, the record has the flight from its start."""
    path = tmp_path / "flight.tlog"
    src = Replay.from_tlog(TLOG, speed=None)
    shift = time.time() - 100 - src.t0
    _tlog_part(path, 0, 60, shift)
    with open(path, "ab") as f:
        f.write(b"\x00\x01\x02\xfd\x10")  # the laptop stopped in the middle of a message
    rec = _resumed_record(path)
    assert len(rec) and rec.mission_complete
    n = len(rec)
    for m in src.messages:
        if m.arrival - src.t0 > 90:
            rec.add(m.msg, m.arrival + shift)
    d = rec.flight().data
    assert len(rec) > n and d.time_flight.iloc[-1] - d.time_flight.iloc[0] == approx(src.duration, abs=5)
    s = flight_state(rec.flight(), LogSetup(), rate=5, name="resumed")
    assert s.gap.sum() / 5 == approx(30, abs=2)


def test_another_flights_recording_is_not_gone_on_from(tmp_path):
    path = tmp_path / "flight.tlog"
    src = Replay.from_tlog(TLOG, speed=None)
    _tlog_part(path, 0, 60, time.time() - 3 * 3600 - src.t0)
    assert len(_resumed_record(path)) == 0  # hours ago
    path.unlink()
    shift = time.time() - 600 - src.t0
    _tlog_part(path, 0, 60, shift)
    rec = _resumed_record(path)
    late = [m for m in src.messages if m.arrival - src.t0 > 90]
    for m in late:  # switched off and on again: later on its own clock, but five minutes out
        rec.add(m.msg, m.arrival + shift + 300)
    first = next(m.msg.time_boot_ms for m in late if m.msg.get_type() == "ATTITUDE") / 1e3
    assert rec.flight().data.time_flight.iloc[0] == approx(first)


def test_a_tlog_through_a_restart_has_two_flights(tmp_path):
    path = tmp_path / "day.tlog"
    _tlog_part(path, 0, 100, 0)
    _tlog_part(path, 0, 180, 1000)
    a, b = tlog_records(path)
    assert a.last_boot < b.last_boot and len(a) < len(b) and b.mission_complete


def test_the_height_starts_with_the_gps_fix(replayed):
    """What stands for the position before the fix is not a height."""
    d = replayed.flight().data.copy()
    d.iloc[:20, d.columns.get_indexer(["pos_latitude", "pos_longitude", "pos_altitude"])] = 0.0
    d.iloc[10:20, d.columns.get_indexer(["pos_latitude"])] = -0.0001  # the EKF's drift from there
    d.iloc[20:24, d.columns.get_loc("pos_altitude")] = 0.2  # the height comes after the position
    s = flight_state(SimpleNamespace(data=d), LogSetup(), rate=5, name="no fix")
    assert s.alt.min() > 3000 and s.alt.isna().iloc[0]


def test_a_battery_change_out_of_contact_starts_again(tmp_path, replayed, aircraft):
    """Switched on again and heard only once its clock is past where the last flight's stopped."""
    src = Replay.from_tlog(TLOG, speed=None)
    path = tmp_path / "day.tlog"
    _tlog_part(path, 0, 60, 0)
    _tlog_part(path, 90, 180, 300)
    a, b = tlog_records(path)
    assert b.last_boot > a.last_boot and b.utc_offset() is not None
    assert b.flight().data.time_flight.iloc[0] > a.last_boot  # nothing of the first flight in it

    rec = _live_record()
    mon = LiveMonitor(SimpleNamespace(record=rec, flight=rec.flight, name="day", last_message_age=0.0), aircraft)
    for m in src.messages:
        if m.arrival - src.t0 < 60:
            rec.add(m.msg, m.arrival)
    mon.update()
    mon.soc0, env = 0.123, mon.env
    for m in src.messages:
        if m.arrival - src.t0 > 90:
            rec.add(m.msg, m.arrival + 300)
    lt = mon.update()
    assert mon.soc0 != 0.123 and mon.env is not env  # the battery and the sun are this flight's
    assert any("autopilot restarted" in x for x in lt["alarms"])


def test_a_clock_correction_on_the_laptop_is_not_a_new_flight():
    src = Replay.from_tlog(TLOG, speed=None)
    rec = _live_record()
    for m in src.messages:
        rec.add(m.msg, m.arrival + (3600.0 if m.arrival - src.t0 > 90 else 0.0))
    d = rec.flight().data.time_flight
    assert d.iloc[-1] - d.iloc[0] == approx(src.duration, abs=5)


def _with_gaps(flight, every: float, start: float = 0.0):
    """The flight with one sample in `every` seconds after `start`."""
    d = flight.data
    t = d.time_flight.to_numpy()
    first = np.r_[True, np.diff(np.floor(t / every)) > 0]
    return SimpleNamespace(data=d[(t < t[0] + start) | first])


def test_telemetry_too_sparse_to_check_the_aircraft_is_an_alarm(replayed, aircraft):
    lt = LiveMonitor(_source(_with_gaps(replayed.flight(), 5.0), replayed), aircraft).update()
    assert lt["status"] == "ok" and lt["estimate"]["airborne"]
    assert any("missing from the telemetry" in a for a in lt["alarms"])
    assert not any("missing from the telemetry" in a for a in LiveMonitor(replayed, aircraft).update()["alarms"])


def test_home_and_the_sun_wait_for_the_gps_fix(replayed, aircraft):
    """Without a mission file the first position before the fix is off Africa."""
    d = replayed.flight().data.copy()
    pos = d.columns.get_indexer(["pos_latitude", "pos_longitude", "pos_altitude"])
    d.iloc[:40, pos] = 0.0
    true = replayed.flight().data.pos_latitude.median()
    seen = SimpleNamespace(data=d.iloc[:40])
    mon = LiveMonitor(SimpleNamespace(flight=lambda: seen, name="no fix", last_message_age=0.0), replace(aircraft, mission=None))
    mon.update()
    assert mon.env is None
    seen.data = d
    lt = mon.update()
    assert mon.env.site.lat == approx(true, abs=0.1) and lt["home"].lat[0] == approx(true, abs=0.1)


def test_no_prediction_until_there_is_a_height(replayed, aircraft):
    """With a mission file, home is known before the GPS has a fix."""
    d = replayed.flight().data.copy()
    d.iloc[:, d.columns.get_indexer(["pos_latitude", "pos_longitude", "pos_altitude"])] = 0.0
    mon = LiveMonitor(_source(SimpleNamespace(data=d), replayed), aircraft)
    lt = mon.update()
    assert np.isnan(lt["estimate"]["alt"]) and mon.env is not None
    assert mon.predict() is None


def test_the_alarm_says_the_right_way_after_a_dropout():
    """The windows are of time: a dropout does not make them reach back to an older leg."""
    t = np.arange(0, 1500, 0.2)
    ratio = np.where(t < 700, 1.4, 1.2)
    rep = pd.DataFrame(dict(t=t, load_low=75.0, load_likely=100.0, load_high=133.0, solar_likely=0.0, power_solar=0.0,
                            power_prop=100.0 * ratio))[(t < 700) | (t > 820)]  # fmt: skip
    for now in np.arange(300, 1500, 20):
        r = residual(rep[rep.t <= now])
        assert "below" not in r["status"]
        assert r["series"].ratio.iloc[-1] == approx(r["last_300s"]["ratio"])
        if now == 680:
            assert r["alarm"] and "above" in r["status"]
        if now > 1120:
            assert not r["alarm"]
    assert "waiting" in residual(rep[rep.t < 30])["status"]  # too little to say inside or outside
    # the time outside the band has the dropout in it, but the dropout alone does not raise the alarm
    high = rep.assign(power_prop=140.0)
    assert residual(high)["outside_for"] == approx(1500 - 120, abs=1)
    late = high.assign(power_prop=np.where(high.t < 690, 100.0, 300.0))
    assert not residual(late[late.t < 860])["alarm"]
