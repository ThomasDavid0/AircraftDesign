import numpy as np
import pytest
from pytest import approx

from acdesign.performance.model import PerformanceModel
from acdesign.performance.solar import SolarArray, SolarPanel, body_to_enu

EFF = {"low": 0.16, "likely": 0.15, "high": 0.13}


def sun_at(elevation_deg, azimuth_deg):
    el, az = np.radians(elevation_deg), np.radians(azimuth_deg)
    return np.array([np.cos(el) * np.sin(az), np.cos(el) * np.cos(az), np.sin(el)])


def test_body_to_enu():
    assert body_to_enu(0, 0, np.pi / 2, (1, 0, 0)) == approx([1, 0, 0], abs=1e-12)  # nose east
    assert body_to_enu(0, 0, 0, (0, 0, -1)) == approx([0, 0, 1])  # top surface up
    up = body_to_enu(np.radians(30), 0, 0, (0, 0, -1))  # banked right, heading north
    assert up == approx([0.5, 0, np.cos(np.radians(30))])  # tilts towards the east


def test_flat_cells_under_an_overhead_sun():
    a = SolarArray.flat(1.0, EFF)
    p = a.power(0, 0, 0, sun_at(90, 0), 1000.0, 100.0, 1100.0)
    assert p == approx(0.15 * 1100)
    assert a.power(0, 0, 0, sun_at(90, 0), 1000.0, 100.0, 1100.0, end="low") > p


def test_power_follows_bank_and_heading_against_a_low_sun():
    a = SolarArray.flat(1.0, EFF)
    sun = sun_at(30, 90)  # low in the east
    bank = np.radians(25)
    towards = a.power(bank, 0, 0, sun, 900.0, 80.0, 530.0)  # heading north, right wing down: faces east
    away = a.power(bank, 0, np.pi, sun, 900.0, 80.0, 530.0)  # heading south, banked right: faces west
    level = a.power(0, 0, 0, sun, 900.0, 80.0, 530.0)
    assert towards > level > away
    # around a loiter the power varies with heading
    yaw = np.linspace(0, 2 * np.pi, 37)
    p = a.power(bank, 0, yaw, sun, 900.0, 80.0, 530.0)
    assert p.shape == (37,) and p.max() / p.min() > 1.5


def test_no_power_from_a_sun_behind_the_cells():
    a = SolarArray([SolarPanel(1.0, (0, 0, 1))], EFF)  # facing down
    assert a.power(0, 0, 0, sun_at(60, 0), 1000.0, 0.0, 866.0, albedo=0.0) == approx(0)


def test_efficiency_ends_must_be_ordered():
    with pytest.raises(ValueError):
        SolarArray.flat(1.0, {"low": 0.13, "likely": 0.15, "high": 0.16})


def test_mace0_wing_cells():
    from acdesign.airfoils import Airfoil
    from acdesign.solar_wing import SolarWing

    wing = SolarWing.straight_to_elliptical("mace0", 19, 18, 2, Airfoil.local("SG6041"))
    a = SolarArray.from_solar_wing(wing, EFF)
    assert a.area == approx(wing.npanels * 0.13**2)
    assert all(p.normal == approx((0, 0, -1)) for p in a.panels)


def test_model_saves_its_solar_array(tmp_path):
    from tests.performance.test_model import true_model

    m = true_model()
    m.solar = SolarArray.flat(0.85, EFF, source="test")
    m2 = PerformanceModel.load(m.save(tmp_path / "m.json"))
    assert m2.solar.area == approx(0.85) and m2.solar.efficiency == EFF
    sun = dict(sun_e=0.0, sun_n=0.0, sun_u=1.0, dni=1000.0, dhi=100.0, ghi=1100.0)
    assert m2.solar_power(0.0, 0.0, 0.0, sun) == approx(0.15 * 0.85 * 1100)
    assert true_model().solar_power(0.0, 0.0, 0.0, sun) == approx(0)
