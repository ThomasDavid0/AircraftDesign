import numpy as np
import pytest
from pytest import approx

from acdesign.atmosphere import Atmosphere
from acdesign.performance.propeller import (
    INCH,
    ConstantPropeller,
    MomentumPropeller,
    PitchPropeller,
    Propeller,
    TablePropeller,
)
from acdesign.performance.propulsion import Battery, DCMotor, FactorMotor, PropulsionSystem

SL = Atmosphere.alt(0)
HIGH = Atmosphere.alt(6000)


def test_battery_ah_round_trips():
    assert Battery.lipo(6, 10).Ah == approx(10)


def test_base_propeller_is_callable():
    rpm, torque = Propeller().calculate(10, 20, 1.2)
    assert rpm == 3000
    assert torque * 2 * 3.141592653589793 * 3000 / 60 == approx(200)


@pytest.fixture(scope="module")
def apc16():
    return TablePropeller.load("16x10E")


def test_table_loads_with_diameter_from_name(apc16):
    assert apc16.diameter == approx(16 * INCH)
    assert apc16.rpms[0] == 1000 and apc16.rpms[-1] == 15000


def test_table_reproduces_a_row_at_sea_level(apc16):
    row = apc16.data[(apc16.data.rpm == 5000)].iloc[20]
    n, D = 5000 / 60, apc16.diameter
    thrust = row.Ct * SL.rho * n**2 * D**4
    op = apc16.operate(thrust, row.J * n * D, SL)
    assert op["rpm"][0] == approx(5000, rel=1e-4)
    assert op["shaft_power"][0] == approx(row.Cp * SL.rho * n**3 * D**5, rel=1e-3)
    assert op["eta_prop"][0] == approx(row.J * row.Ct / row.Cp, rel=1e-3)


def test_table_matches_reynolds_number_at_altitude(apc16):
    # blade Re goes with rho / mu, so 6000 m is about 0.6 of the sea-level rpm
    assert apc16.rpm_scale(HIGH) == approx(0.605, abs=0.005)
    assert apc16.rpm_scale(SL) == approx(1.0)


def test_table_flags_thrust_it_cannot_make(apc16):
    op = apc16.operate([10.0, 5000.0], 20.0, HIGH)
    assert op["prop_in_range"].tolist() == [True, False]
    assert np.isnan(op["shaft_power"][1])


def test_table_low_end_divides_cp(apc16):
    likely = apc16.operate(10, 20, HIGH)["shaft_power"][0]
    assert apc16.operate(10, 20, HIGH, "high")["shaft_power"][0] == approx(likely / 0.85)
    assert apc16.operate(10, 20, HIGH, "low")["shaft_power"][0] == approx(likely)


def test_momentum_efficiency_is_ideal_times_profile():
    prop = MomentumPropeller(0.4)
    T, V = 20.0, 12.0
    vi = (-V + np.sqrt(V**2 + 2 * T / (HIGH.rho * np.pi * 0.2**2))) / 2
    op = prop.operate(T, V, HIGH)
    assert op["eta_prop"] == approx(0.80 * V / (V + vi))
    assert np.isnan(op["rpm"])  # no pitch, no rpm


def test_momentum_bigger_prop_is_more_efficient_in_the_climb():
    small = MomentumPropeller(16 * INCH).operate(25, 12, HIGH)["eta_prop"]
    big = MomentumPropeller(21 * INCH).operate(25, 12, HIGH)["eta_prop"]
    assert big > small + 0.03


def test_momentum_rpm_is_close_to_apc(apc16):
    prop = MomentumPropeller(16 * INCH, 10 * INCH)
    rpm = prop.operate(15, 20, HIGH)["rpm"]
    assert rpm == approx(apc16.operate(15, 20, HIGH)["rpm"][0], rel=0.25)


@pytest.mark.parametrize("name, pitch", [("12x6E", 6), ("16x10E", 10), ("21x13E", 13)])
@pytest.mark.parametrize("atm", [SL, HIGH])
def test_pitch_prop_is_close_to_apc_at_every_loading(name, pitch, atm):
    apc = TablePropeller.load(name)
    V, loading = (a.ravel() for a in np.meshgrid([12.0, 20.0, 28.0], [0.03, 0.06, 0.2, 1.0]))
    T = loading * atm.rho * V**2 * apc.diameter**2
    table, op = apc.operate(T, V, atm), PitchPropeller(apc.diameter, pitch * INCH).operate(T, V, atm)
    ok = table["prop_in_range"] & op["prop_in_range"]
    assert ok.sum() >= 9
    assert op["shaft_power"][ok] == approx(table["shaft_power"][ok], rel=0.12)
    assert op["rpm"][ok] == approx(table["rpm"][ok], rel=0.08)


def test_pitch_prop_loses_efficiency_when_lightly_loaded():
    # MACE0's level flight: about 2 N per 12x6 prop at 16 m/s
    T = np.array([2.0, 8.0])
    pitch = PitchPropeller(12 * INCH, 6 * INCH).operate(T, 16.0, SL)["eta_prop"]
    momentum = MomentumPropeller(12 * INCH).operate(T, 16.0, SL)["eta_prop"]
    assert pitch[0] < pitch[1] - 0.03
    assert pitch[0] < 0.8 * momentum[0]


def test_pitch_prop_at_no_thrust():
    op = PitchPropeller(12 * INCH, 6 * INCH).operate([0.0, 0.0], [0.0, 16.0], SL)
    assert op["shaft_power"][0] == 0  # standing still
    assert op["shaft_power"][1] > 0  # turned at the rpm of zero thrust
    assert not op["prop_in_range"].any()


def test_pitch_prop_flags_points_outside_its_fit():
    op = PitchPropeller(16 * INCH, 10 * INCH).operate([10.0, 0.5, 60.0, 130.0], [20.0, 20.0, 10.0, 28.0], SL)
    assert op["prop_in_range"].tolist() == [True, False, False, False]


def test_dc_motor_worked_case():
    motor = DCMotor(kv=500, rm=0.1, i0=1.0, esc_efficiency=0.95)
    kv = 500 * np.pi / 30
    torque, rpm = 0.2, 5000.0
    current = 1.0 + torque * kv
    volts = current * 0.1 + rpm * np.pi / 30 / kv
    op = motor.operate(rpm, torque, torque * rpm * np.pi / 30)
    assert op["current"] == approx(current)
    assert op["voltage"] == approx(volts)
    assert op["power"] == approx(volts * current / 0.95)
    assert op["motor_ok"]


def test_dc_motor_flags_voltage_and_current():
    motor = DCMotor(kv=500, rm=0.1, i0=1.0, max_current=10.0)
    shaft = 0.2 * 5000 * np.pi / 30
    assert not motor.operate(5000.0, 0.2, shaft, voltage=10.0)["motor_ok"]  # needs 11.1 V
    assert not motor.operate(5000.0, 0.2, shaft, voltage=24.0)["motor_ok"]  # 11.5 A
    assert DCMotor(500, 0.1, 1.0).operate(5000.0, 0.2, shaft, voltage=24.0)["motor_ok"]


def test_factor_motor_range_and_rpm_flag():
    motor = FactorMotor(0.85, max_rpm=6000, factor_range=(0.8, 0.85, 0.88))
    assert motor.operate(5000, 1, 100.0, end="high")["power"] == approx(125.0)
    assert motor.operate(5000, 1, 100.0, end="low")["power"] == approx(100 / 0.88)
    assert not motor.operate(7000, 1, 100.0)["motor_ok"]
    assert motor.operate(np.nan, np.nan, 100.0)["motor_ok"]  # no rpm, nothing to flag


def test_system_splits_thrust_between_motors():
    one = PropulsionSystem(ConstantPropeller(0.6, 3000), FactorMotor(0.85))
    two = PropulsionSystem(ConstantPropeller(0.6, 3000), FactorMotor(0.85), n=2)
    assert two(SL, 20, 10)[0] == approx(one(SL, 20, 10)[0])
    assert one(SL, 20, 10)[0] == approx(200 / 0.51)


def test_power_band_combines_drag_and_propulsion_root_sum_square():
    system = PropulsionSystem(
        MomentumPropeller(16 * INCH), FactorMotor(0.85, factor_range=(0.8, 0.85, 0.88))
    )
    band = system.power_band(HIGH, 20.0, 10.0, 9.0, 11.0)
    p = band["power"]
    assert band["power_low"] == approx(
        p - np.hypot(p - band["power_drag_low"], p - band["power_prop_low"])
    )
    assert band["power_high"] == approx(
        p + np.hypot(band["power_drag_high"] - p, band["power_prop_high"] - p)
    )
    assert band["power_low"] < band["power_drag_low"] < p < band["power_drag_high"] < band["power_high"]
    assert band["propulsion_feasible"]
