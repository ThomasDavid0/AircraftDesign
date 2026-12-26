"""The post-flight tool on made-up flights whose true model is known."""

import json
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from pytest import approx

pytest.importorskip("pvlib")
pytest.importorskip("flightdata")

from acdesign.flighttest import fit  # noqa: E402
from acdesign.live import Aircraft  # noqa: E402
from acdesign.performance.model import PerformanceModel  # noqa: E402

from .synthetic import UTC, flight, truth  # noqa: E402

ROOT = Path(__file__).parents[2]
MACE2 = ROOT / "examples" / "solar_plane" / "mace2" / "mace2_aircraft.json"
TLOG = ROOT / "packages" / "FlightData" / "test" / "data" / "sitl_short.tlog"


@pytest.fixture(scope="module")
def ac():
    return Aircraft.from_json(MACE2)


@pytest.fixture(scope="module")
def fitted(ac):
    make = flight(truth(ac.model))
    log = fit.analyse_state("a.bin", make, ac.model, ac.setup, ac.mass, UTC)
    check = fit.analyse_state("b.bin", flight(truth(ac.model), speeds=(11, 14), seed=1), ac.model, ac.setup, ac.mass, UTC)
    return fit.fit_results(ac, [log], [check])


def test_a_log_is_analysed(ac, fitted):
    s = fitted.logs[0].summary
    assert s["airspeed_scale"] == approx(1.05, abs=0.005)
    assert s["resistance"] == approx(0.04, abs=0.003)
    assert s["glides"] >= 30 and s["powered"] >= 30
    assert s["solar_ratio"] == approx(1.0, abs=0.02)
    assert s["load_ratio"] > 1.2  # the made-up aircraft needs more than the prediction


def test_the_flight_model_is_the_true_one(ac, fitted):
    m, t = fitted.models["flight"], truth(ac.model)
    V = np.array([11.0, 13, 16])
    assert m.operate(V, 1.2)["cd"] == approx(t.operate(V, 1.2)["cd"], rel=0.03)
    assert m.operate(V, 1.2)["power"] == approx(t.operate(V, 1.2)["power"], rel=0.04)
    # and at the altitude of the campaign, which it was not fitted at
    assert m.operate(16.0, 0.66)["power"] == approx(t.operate(16.0, 0.66)["power"], rel=0.06)
    c = fitted.comparison.set_index(["model", "windows"]).ratio
    assert c["MACE2 flight", "check powered"] == approx(1.0, abs=0.04)
    assert c["MACE2 hybrid", "check powered"] == approx(1.0, abs=0.06)
    assert c["MACE2 predicted", "check powered"] > 1.2


def test_freewheeling_glides_are_left_out_of_the_polar(ac, fitted):
    other = fit.analyse_state("free.bin", flight(truth(ac.model, cd0=0.035), seed=2), ac.model, ac.setup, ac.mass)
    r = fit.fit_results(ac, [fitted.logs[0], other], freewheeling=["free.bin"])
    clean = fitted.models["flight"].polars["likely"]
    assert r.models["flight"].polars["likely"].cd0 == approx(clean.cd0, abs=1e-6)
    with pytest.raises(ValueError, match="not given"):
        fit.fit_results(ac, [other], freewheeling=["typo.bin"])


def test_no_glides_gives_the_hybrid_only_and_says_so(ac):
    log = fit.analyse_state("c.bin", flight(truth(ac.model), glides=False, max_throttle=60), ac.model, ac.setup, ac.mass)
    r = fit.fit_results(ac, [log])
    assert set(r.models) == {"hybrid"}
    text = " ".join(r.notes)
    assert "glide windows" in text and "full throttle" in text
    assert r.models["hybrid"].propulsion["likely"].max_power == np.inf


def test_an_impossible_fit_is_rejected(ac, tmp_path):
    """The battery monitor reads a tenth of the load: no model comes out, nor an aircraft file."""
    make = flight(truth(ac.model))
    low = lambda s: make(s).assign(power_prop=lambda d: d.power_prop / 10)  # noqa: E731
    r = fit.fit_results(ac, [fit.analyse_state("d.bin", low, ac.model, ac.setup, ac.mass)])
    assert not r.models and any("rejected" in n for n in r.notes)
    fit.write_outputs(r, ac, MACE2, tmp_path)
    assert not (tmp_path / "aircraft.json").exists() and (tmp_path / "report.md").exists()
    with pytest.raises(ValueError, match="already holds"):
        fit.write_outputs(r, ac, MACE2, tmp_path)


def test_outputs_load_in_the_live_tool(ac, fitted, tmp_path):
    fit.write_outputs(fitted, ac, MACE2, tmp_path)
    new = Aircraft.from_json(tmp_path / "aircraft.json")
    assert new.model.name == "MACE2 hybrid" and new.model.solar.area == approx(ac.model.solar.area)
    assert new.battery.resistance == approx(0.04, abs=0.003) and new.props == ac.props
    assert "placeholders" in (tmp_path / "report.md").read_text(encoding="utf-8")
    assert PerformanceModel.load(tmp_path / "model_flight.json").source["glide_windows"] >= 30


def test_props_are_needed(ac, fitted):
    with pytest.raises(ValueError, match="props"):
        fit.fit_results(replace(ac, props=None), fitted.logs)


@pytest.mark.skipif(not TLOG.exists(), reason="the FlightData submodule is not checked out")
def test_the_command_reads_a_tlog(tmp_path, capsys):
    """SITL's battery current is not a propulsion model: the report is written and the fit rejected."""
    sitl = ROOT / "examples" / "sitl" / "sitl_aircraft.json"
    fit.main([str(sitl), str(TLOG), "--out", str(tmp_path)])
    out = capsys.readouterr().out
    assert "| SITL plane | powered |" in out and "rejected" in out and "no new aircraft file" in out
    assert not (tmp_path / "aircraft.json").exists()
    assert json.loads(sitl.read_text(encoding="utf-8"))["model"] == "sitl_plane_model.json"


def test_the_motor_limit_is_sustained_full_throttle_not_the_peak(ac):
    """A one-sample peak is the spin-up's: it is not what the motor can hold in a climb."""
    make = flight(truth(ac.model))

    def climb(setup):
        d = make(setup)
        i = d.index[(d.throttle > 0) & (d.alt > 200)][:300]  # 30 s
        d.loc[i, "throttle"] = 100.0
        d.loc[i, "power_prop"] = np.linspace(620, 580, len(i))
        d.loc[i[0], "power_prop"] = 2000.0
        return d

    log = fit.analyse_state("e.bin", climb, ac.model, ac.setup, ac.mass)
    assert log.summary["max_power"] == approx(600, abs=5)
    r = fit.fit_results(ac, [log])
    assert r.models["hybrid"].propulsion["likely"].max_power == approx(600, abs=5)
    assert any("thinner air" in n for n in r.notes)


def test_the_report_says_what_to_do_about_the_airspeed_scale(fitted):
    note = next(n for n in fitted.notes if "ARSPD_RATIO" in n)
    assert "not both" in note and f"by {fitted.logs[0].summary['airspeed_scale'] ** 2:.3f}" in note


def test_the_field_temperature_sets_the_density(ac):
    """15 degrees warmer than the standard atmosphere is about 5% less dense."""
    from acdesign.atmosphere import isa_temperature

    seen = []

    def make(setup):
        seen.append(setup.temperature_offset)
        d = flight(truth(ac.model))(setup)
        return d.assign(temperature=isa_temperature(d.alt) + setup.temperature_offset)

    fit.analyse_state("t.bin", make, ac.model, ac.setup, ac.mass, temperature=isa_temperature(100.0) - 273.15 + 15)
    assert seen[-1] == approx(15, abs=0.1)


def test_low_solar_blames_the_cells_only_when_the_monitor_works(ac):
    """The note tells the user to lower cell_power, so a missing or dead solar monitor must not raise it."""
    make = flight(truth(ac.model))

    def notes(factor, setup=ac.setup):
        log = fit.analyse_state("s.bin", lambda s: make(s).assign(power_solar=lambda d: factor * d.power_solar),
                                ac.model, setup, ac.mass, UTC)  # fmt: skip
        return log.notes

    assert any("lower cell_power" in n for n in notes(0.6))
    assert not any("lower cell_power" in n for n in notes(0.0, replace(ac.setup, solar_batteries=())))
    dead = notes(0.0)
    assert any("not measuring" in n for n in dead) and not any("lower cell_power" in n for n in dead)


def test_a_moment_on_the_bench_does_not_cost_the_other_flights(ac, monkeypatch):
    """A .tlog through several power-ups, one without the battery monitors yet."""
    make = flight(truth(ac.model))

    def state(source, setup, rate, name):
        if source == "bench":
            raise ValueError(f"{name}: no data from battery monitor 0")
        return make(setup)

    monkeypatch.setattr(fit, "flight_state", state)
    monkeypatch.setattr(fit, "_read", lambda path: [(s, None, 5.0) for s in ("one", "bench", "two")])
    logs = fit.analyse_log("day.tlog", ac, ac.mass)
    assert [x.name for x in logs] == ["day.tlog part 1", "day.tlog part 3"]
    r = fit.fit_results(ac, logs, freewheeling=["day.tlog"])  # the file's name is all its flights
    assert set(r.models) == {"hybrid"}
    monkeypatch.setattr(fit, "_read", lambda path: [("bench", None, 5.0)])
    with pytest.raises(ValueError, match="battery monitor 0"):
        fit.analyse_log("day.tlog", ac, ac.mass)


def test_a_flight_without_a_scale_of_its_own_takes_the_others(ac, monkeypatch):
    """Uncorrected, its windows would sit beside corrected ones and halve the advice on ARSPD_RATIO."""
    make = flight(truth(ac.model))

    def state(source, setup, rate, name):
        d = make(setup)
        return d[d.t < 80].reset_index(drop=True) if source == "short" else d

    monkeypatch.setattr(fit, "flight_state", state)
    monkeypatch.setattr(fit, "_read", lambda path: [(s, None, 5.0) for s in ("short", "whole")])
    r = fit.fit_logs(ac, ["day.tlog"])
    short, whole = r.logs
    assert short.calibration is None and whole.calibration is not None
    scale = whole.summary["airspeed_scale"]
    assert scale == approx(1.05, abs=0.005) and short.summary["airspeed_scale"] == scale
    assert any("the other flights'" in n for n in short.notes) and not any("from the aircraft file" in n for n in short.notes)
    assert f"by {scale**2:.3f}" in next(n for n in r.notes if "ARSPD_RATIO" in n)
    alone = fit.fit_results(ac, [fit.analyse_state("s", lambda s: state("short", s, 5.0, "s"), ac.model, ac.setup, ac.mass), whole])
    assert f"by {scale**2:.3f}" in next(n for n in alone.notes if "ARSPD_RATIO" in n)  # nor does it count without that
