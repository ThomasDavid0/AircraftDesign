import numpy as np
import pandas as pd
import pytest
from pytest import approx

from acdesign.atmosphere import Atmosphere
from acdesign.performance.fit import (
    compare,
    model_from_flight,
    polar_from_glides,
    polar_from_sweeps,
    propulsion_from_powered,
    propulsion_table,
)
from acdesign.performance.model import (
    G,
    MomentumPropulsion,
    PerformanceModel,
    PitchPropulsion,
    QuadraticPolar,
    TablePolar,
    isa_temperature_at_density,
    TablePropulsion,
)
from acdesign.performance.propeller import INCH, MomentumPropeller
from acdesign.performance.propulsion import FactorMotor, PropulsionSystem

MASS, S, CHORD = 4.5, 1.28, 0.26
TRUE_POLAR = QuadraticPolar(0.021, 0.012)
TRUE_PROP = MomentumPropulsion(2, 12 * INCH, 0.62, idle_power=40.0, off_power=12.0)


def true_model() -> PerformanceModel:
    ends = {e: TRUE_POLAR for e in ("low", "likely", "high")}
    props = {e: TRUE_PROP for e in ("low", "likely", "high")}
    return PerformanceModel("true", MASS, S, CHORD, 1.1, ends, props)


def synthetic_windows(n=120, noise=0.0, seed=1) -> pd.DataFrame:
    """Steady windows flown by the true model, with noise on the energy rate
    (vertical air motion) and on the battery power."""
    rng = np.random.default_rng(seed)
    m = true_model()
    rows = []
    for kind in ("glide", "powered"):
        V = rng.uniform(10, 24, n)
        rho = np.full(n, 1.2)
        T = isa_temperature_at_density(rho)
        mu = 1.81e-5 * np.ones(n)
        if kind == "glide":
            sink = m.sink_rate(V, rho, T)
            climb = -sink + noise * rng.normal(0, 0.3, n)
            power = np.full(n, TRUE_PROP.off_power)
        else:
            climb = rng.uniform(-0.5, 1.0, n)
            op = m.operate(V, rho, T, climb=climb)
            power = op["power"] * (1 + noise * rng.normal(0, 0.05, n))
        rows.append(
            pd.DataFrame(
                dict(
                    kind=kind, tas=V, rho=rho, mu=mu, load_factor=1.0, climb=climb, dVdt=0.0,
                    edot=G * climb, power_prop=power, power_solar=0.0,
                )
            )
        )  # fmt: skip
    return pd.concat(rows, ignore_index=True)


def test_operate_level_flight_balances_lift_and_weight():
    m = true_model()
    op = m.operate(15.0, 1.2)
    assert 0.5 * 1.2 * 15**2 * S * op["cl"] == approx(MASS * G)
    assert op["thrust"] == approx(op["drag"])
    assert op["power"] > TRUE_PROP.idle_power
    assert bool(op["feasible"])


def test_operate_flags_stall_and_glides_with_motor_off():
    m = true_model()
    slow = m.operate(5.0, 1.2)
    assert slow["stall_margin"] < 1 and not slow["feasible"]
    assert m.stall_speed(1.2) == approx(np.sqrt(2 * MASS * G / (1.2 * S * 1.1)))
    down = m.operate(15.0, 1.2, climb=-3.0)
    assert down["gliding"] and down["power"] == approx(TRUE_PROP.off_power)


def test_operate_is_vectorised():
    m = true_model()
    op = m.operate(np.linspace(10, 25, 50), np.linspace(0.6, 1.2, 50))
    assert op["power"].shape == (50,)
    assert np.all(np.diff(m.operate(np.linspace(14, 25, 10), 1.2)["power"]) > 0)


def test_save_and_load_round_trip(tmp_path):
    m = true_model()
    m2 = PerformanceModel.load(m.save(tmp_path / "m.json"))
    V = np.linspace(10, 25, 7)
    assert m2.operate(V, 0.8)["power"] == approx(m.operate(V, 0.8)["power"])
    assert m2.polars["likely"] == m.polars["likely"]


def test_missing_end_raises():
    with pytest.raises(ValueError, match="no high end"):
        PerformanceModel("x", 1, 1, 1, 1, {"low": TRUE_POLAR, "likely": TRUE_POLAR}, {e: TRUE_PROP for e in ("low", "likely", "high")})


def test_table_polar_scales_profile_drag_with_reynolds_number():
    p = TablePolar([0.2, 0.6], [0.02, 0.03], [0.001, 0.01], re_ref=2e5, re_exponent=-0.2)
    assert p.cd(0.4, 2e5) == approx(0.025 + 0.0055)
    assert p.cd(0.4, 4e5) == approx(0.025 * 2**-0.2 + 0.0055)
    assert not p.flags(0.8, 2e5)["cl_in_range"]


def test_polar_from_sweeps_recovers_the_reynolds_exponent():
    def sweep(alt):
        atm = Atmosphere.alt(alt)
        u = np.linspace(10, 25, 12)
        cl = 2 * MASS * G / (atm.rho * u**2 * S)
        re = atm.rho * u * CHORD / atm.mu
        cdi = cl**2 / (np.pi * 0.9 * 12)
        cdp = (0.015 + 0.01 * cl**2) * (re / 2e5) ** -0.25
        df = pd.DataFrame(dict(u=u, cl=cl, induced_cd=cdi, cd=cdp + cdi))
        return atm, df.assign(cd_low=0.95 * df.cd, cd_high=1.1 * df.cd)

    polars, report = polar_from_sweeps([sweep(0), sweep(3000)], CHORD)
    assert report["re_exponent"] == approx(-0.25, abs=0.01)
    atm = Atmosphere.alt(1500)
    cl, re = 0.4, atm.rho * 16 * CHORD / atm.mu
    expected = (0.015 + 0.01 * cl**2) * (re / 2e5) ** -0.25 + cl**2 / (np.pi * 0.9 * 12)
    assert polars["likely"].cd(cl, re) == approx(expected, rel=0.01)
    assert polars["low"].cd(cl, re) < polars["likely"].cd(cl, re) < polars["high"].cd(cl, re)


def test_propulsion_table_matches_the_system():
    system = PropulsionSystem(MomentumPropeller(12 * INCH), FactorMotor(0.85), n=2)
    table = propulsion_table(system)["likely"]
    atm = Atmosphere.alt(2000)
    power, ok = table.power(12.0, 16.0, atm.rho)
    assert power == approx(system(atm, 16.0, 12.0)[0], rel=0.02)
    assert ok
    _, off_grid = table.power(12.0, 80.0, atm.rho)
    assert not off_grid


def test_flight_fit_recovers_the_true_model():
    w = synthetic_windows()
    m = model_from_flight(w[w.kind == "glide"], w[w.kind == "powered"], "fit", MASS, S, CHORD, 1.1, 2, 12 * INCH)
    pol = m.polars["likely"]
    assert pol.cd0 == approx(TRUE_POLAR.cd0, rel=0.02)
    assert pol.k == approx(TRUE_POLAR.k, rel=0.05)
    prop = m.propulsion["likely"]
    assert prop.efficiency == approx(TRUE_PROP.efficiency, rel=0.02)
    assert prop.idle_power == approx(TRUE_PROP.idle_power, abs=2)
    assert prop.off_power == approx(TRUE_PROP.off_power)


def test_flight_fit_ends_bracket_and_do_not_cross():
    w = synthetic_windows(noise=1.0)
    m = model_from_flight(w[w.kind == "glide"], w[w.kind == "powered"], "fit", MASS, S, CHORD, 1.1, 2, 12 * INCH)
    V = np.linspace(10, 24, 15)
    p = {e: m.operate(V, 1.2, end=e)["power"] for e in ("low", "likely", "high")}
    assert np.all(p["low"] <= p["likely"]) and np.all(p["likely"] <= p["high"])
    c = compare(m, w[w.kind == "powered"], MASS)
    assert c.measured.sum() / c.likely.sum() == approx(1, abs=0.03)


def test_polar_from_glides_needs_enough_windows():
    w = synthetic_windows(n=3)
    with pytest.raises(ValueError, match="need at least 5"):
        polar_from_glides(w[w.kind == "glide"], MASS, S, CHORD)


def test_polynomial_propulsion_fit_recovers_a_sitl_like_battery():
    """SITL: power = V x 50 A x (T / 28 N)^2, no momentum theory."""
    from acdesign.performance.model import PolynomialPropulsion

    true = PolynomialPropulsion(0.0, 12.6 * 50 / 28**2, 0.0, 0.0)
    w = synthetic_windows()
    powered = w[w.kind == "powered"].copy()
    m = true_model()
    op = m.operate(powered.tas, powered.rho, None, MASS, 1.0, powered.climb, 0.0)
    powered["power_prop"] = true.power(op["thrust"], powered.tas, powered.rho)[0]
    fitted = model_from_flight(w[w.kind == "glide"], powered, "sitl", MASS, S, CHORD, 1.1, 1, 0.25,
                               propulsion_kind="polynomial")  # fmt: skip
    p = fitted.propulsion["likely"]
    assert isinstance(p, PolynomialPropulsion) and p.c2 == approx(true.c2, rel=0.05)
    T = np.array([5.0, 10.0])
    assert fitted.propulsion["low"].power(T, 15, 1.0)[0].tolist() <= fitted.propulsion["high"].power(T, 15, 1.0)[0].tolist()


def test_pitch_propulsion_fit_recovers_the_truth_and_saves(tmp_path):
    true = PitchPropulsion(2, 12 * INCH, 6 * INCH, 0.75, idle_power=30.0, off_power=12.0)
    w = synthetic_windows()
    w = w[w.kind == "powered"].reset_index(drop=True)
    m = true_model()
    m.propulsion = {e: true for e in m.propulsion}
    w["power_prop"] = m.operate(w.tas, w.rho, climb=w.climb)["power"]
    ends = {e: TRUE_POLAR for e in ("low", "likely", "high")}
    args = (w, ends, MASS, S, CHORD, 2, 12 * INCH, 12.0)
    fit, _ = propulsion_from_powered(*args, n_boot=20, kind="pitch", pitch=6 * INCH)
    assert fit["likely"].efficiency == approx(0.75, abs=0.01)
    assert fit["likely"].idle_power == approx(30.0, abs=1.5)
    m.propulsion = fit
    m2 = PerformanceModel.load(m.save(tmp_path / "m.json"))
    assert m2.operate(15.0, 0.8)["power"] == approx(m.operate(15.0, 0.8)["power"])
    with pytest.raises(ValueError, match="pitch"):
        propulsion_from_powered(*args, kind="pitch")


def test_a_propulsion_table_gives_a_scalar_for_a_scalar():
    t = TablePropulsion([0.6, 1.3], [5, 30], [0, 50], np.full((2, 2, 2), 100.0), np.ones((2, 2, 2), bool), idle_power=5.0)
    p, ok = t.power(10.0, 12.0, 1.0)
    assert np.ndim(p) == 0 and float(p) == approx(105.0) and np.ndim(ok) == 0 and ok
    assert t.power(np.full(3, 10.0), 12.0, 1.0)[0].shape == (3,)


def test_the_propulsion_table_covers_a_cold_high_pressure_day_at_sea_level():
    """1040 hPa and -10 C is denser than the ISA at sea level: the table has it."""
    from acdesign.performance.fit import TABLE_ALTITUDES

    rho = 104000 / (287.05 * 263.15)
    assert Atmosphere.alt(float(TABLE_ALTITUDES[0])).rho > rho > 1.225
