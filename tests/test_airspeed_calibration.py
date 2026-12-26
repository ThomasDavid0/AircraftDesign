import numpy as np
import pandas as pd
from loguru import logger
from pytest import approx

from acdesign.flightlog import AirspeedCalibration, airspeed_calibration, check_airspeed_calibration
from tests.performance.test_model import MASS, S, CHORD, synthetic_windows


def circling(scale_true=1.08, noise=0.2, applied=1.0, seed=0) -> pd.DataFrame:
    """Circles in a steady wind, logged airspeed 1/scale_true of the true one."""
    rng = np.random.default_rng(seed)
    t = np.arange(0, 600, 0.5)
    yaw = np.mod(t / 30, 2 * np.pi)
    tas = 16.0
    return pd.DataFrame(
        dict(
            t=t, yaw=yaw, vz=0.0, tas=tas / scale_true * applied, airspeed_scale=applied,
            vn=tas * np.cos(yaw) + 3 + rng.normal(0, noise, len(t)),
            ve=tas * np.sin(yaw) - 2 + rng.normal(0, noise, len(t)),
        )
    )  # fmt: skip


def messages():
    out = []
    sink = logger.add(lambda m: out.append(m.record["message"]), level="WARNING")
    return out, sink


def test_a_good_calibration_passes():
    out, sink = messages()
    cal = airspeed_calibration(circling(1.01), log="a.bin")
    logger.remove(sink)
    assert cal.scale == approx(1.01, abs=0.005)
    assert cal.warnings == [] and out == []


def test_a_large_scale_warns_and_is_logged():
    out, sink = messages()
    cal = airspeed_calibration(circling(1.06), log="a.bin")
    logger.remove(sink)
    assert len(cal.warnings) == 1 and "ARSPD_RATIO" in cal.warnings[0]
    assert out == cal.warnings


def test_the_scale_is_relative_to_the_logged_airspeed():
    """Estimated on a state that already has a scale applied, the result is
    still true over logged airspeed."""
    cal = airspeed_calibration(circling(1.06, applied=1.06), log="a.bin")
    assert cal.scale == approx(1.06, abs=0.005)


def test_a_noisy_wind_triangle_warns():
    cal = airspeed_calibration(circling(1.0, noise=3.0), log="a.bin")
    assert any("not well determined" in w for w in cal.warnings)


def test_logs_that_disagree_warn():
    cals = [AirspeedCalibration("a", 1.00, 0.5, 100), AirspeedCalibration("b", 1.029, 0.5, 100)]
    assert check_airspeed_calibration(cals) == []
    cals[1].scale = 1.035
    w = check_airspeed_calibration(cals)
    assert any("disagree" in x for x in w) and any("b:" in x and "ARSPD_RATIO" in x for x in w)


def test_windows_without_an_estimated_or_applied_scale_warn():
    win = pd.DataFrame(dict(log=["a", "a", "b"], airspeed_scale=[1.02, 1.02, 1.0]))
    cal = AirspeedCalibration("a", 1.02, 0.5, 100)
    assert check_airspeed_calibration([cal], win.iloc[:2]) == []
    assert any("b: its windows are fitted without" in x for x in check_airspeed_calibration([cal], win))
    cal.scale = 1.01
    assert any("not applied" in x for x in check_airspeed_calibration([cal], win.iloc[:2]))
    assert any("without the airspeed scale" in x for x in check_airspeed_calibration(None, win))


def test_the_warnings_go_into_the_saved_model(tmp_path):
    from acdesign.performance.fit import model_from_flight
    from acdesign.performance.model import PerformanceModel
    from acdesign.performance.propeller import INCH

    w = synthetic_windows().assign(log="a.bin", airspeed_scale=1.05)
    glides, powered = w[w.kind == "glide"], w[w.kind == "powered"]
    cal = AirspeedCalibration("a.bin", 1.05, 0.6, 1000)
    m = model_from_flight(glides, powered, "m", MASS, S, CHORD, 1.1, 2, 12 * INCH, airspeed_calibration=[cal])
    m2 = PerformanceModel.load(m.save(tmp_path / "m.json"))
    src = m2.source["airspeed_calibration"]
    assert src["logs"][0]["scale"] == 1.05
    assert len(src["warnings"]) == 1 and "ARSPD_RATIO" in src["warnings"][0]
    bare = model_from_flight(glides, powered, "m", MASS, S, CHORD, 1.1, 2, 12 * INCH)
    assert "without the airspeed scale" in bare.source["airspeed_calibration"]["warnings"][0]
