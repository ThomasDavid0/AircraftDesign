from pytest import approx

from acdesign.performance.propeller import Propeller
from acdesign.performance.propulsion import Battery


def test_battery_ah_round_trips():
    assert Battery.lipo(6, 10).Ah == approx(10)


def test_base_propeller_is_callable():
    rpm, torque = Propeller().calculate(10, 20, 1.2)
    assert rpm == 3000
    assert torque * 2 * 3.141592653589793 * 3000 / 60 == approx(200)
