import geometry as g
import numpy as np
import pandas as pd
import pytest
from pytest import approx

from acdesign.aircraft import Aircraft, Wing, WingPanel, Wings
from acdesign.atmosphere import Atmosphere
from acdesign.performance.propeller import ConstantPropeller
from acdesign.performance.propulsion import FactorMotor, PropulsionSystem
from acdesign.solar_wing import CELL_VOLTAGE, G, assess_solar_performance

PROP_EFF, MOTOR_EFF = 0.6, 0.85


@pytest.fixture
def aircraft():
    wing = Wing("wing", g.P0(), [WingPanel.trapz_crct(4.0, 0.5, 0.4)])
    return Aircraft(
        "test",
        [Wings(g.P0(), [wing])],
        [],
        ref_wing=0,
        reference_point=g.PX(0.1),
        mass=g.Mass.point(8.0),
        pitch_control=None,
        yaw_control=None,
        propulsion=PropulsionSystem(
            ConstantPropeller(PROP_EFF, 3000), FactorMotor(MOTOR_EFF)
        ),
    )


def sweep(power_30=600.0):
    """Synthetic sweep: power rising with u, power_30 W at 30 m/s."""
    u = np.arange(10.0, 31.0)
    power = 100 + (power_30 - 100) * ((u - 10) / 20) ** 2
    return pd.DataFrame(dict(u=u, power=power, cd=np.full(len(u), 0.03)))


def test_solar_endurance_divides_by_net_power(aircraft):
    summary = assess_solar_performance(sweep(600.0), aircraft, npanels=80, cell_power=2.5)
    energy_wmin = summary["cruise_capacity"] * CELL_VOLTAGE * 6 * 60
    # 200 W of sun leaves the battery to supply 400 W
    assert summary["endurance_sun"][30] == approx(energy_wmin / 400.0, rel=1e-6)
    assert summary["endurance_no_sun"][30] == approx(energy_wmin / 600.0, rel=1e-6)


def test_solar_endurance_unlimited_when_sun_covers_power(aircraft, capsys):
    summary = assess_solar_performance(sweep(600.0), aircraft, npanels=240, cell_power=2.5)
    assert summary["endurance_sun"][30] == np.inf
    assert "energy-neutral" in capsys.readouterr().out


def test_climb_energy_goes_through_propulsion(aircraft):
    results = sweep(600.0)
    summary = assess_solar_performance(
        results, aircraft, npanels=80, battery_cells=6, climb_height=2000, climb_time=900
    )
    u = 10.0  # minimum power speed of the sweep
    assert summary["climb_speed"] == u
    atm = Atmosphere.alt(6000)
    drag_power = 0.5 * atm.rho * u**3 * aircraft.S * 0.03
    eta = PROP_EFF * MOTOR_EFF
    # level-flight power plus potential energy, both through the propulsive losses
    energy = drag_power / eta * 900 + 8.0 * G * 2000 / eta
    assert summary["climb_power"] * 900 == approx(energy, rel=1e-6)
    assert summary["climb_capacity"] == approx(energy / (6 * CELL_VOLTAGE * 3600), rel=1e-6)


def test_climb_speed_can_be_chosen(aircraft):
    summary = assess_solar_performance(sweep(600.0), aircraft, npanels=80, climb_speed=15.0)
    assert summary["climb_speed"] == 15.0


def test_invalid_sweep_points_are_dropped(aircraft, capsys):
    results = sweep(600.0)
    flagged = results.assign(
        valid=results.u >= 12,
        re_in_range=True,
        cl_in_range=results.u >= 12,
        max_cl_clmax=np.where(results.u >= 12, 0.8, 1.2),
    )
    # stalled points report nonsense power that must not reach the fit
    flagged.loc[~flagged.valid, "power"] = 5.0
    summary = assess_solar_performance(flagged, aircraft, npanels=80)
    out = capsys.readouterr().out

    assert summary["dropped_speeds"] == [10.0, 11.0]
    assert "Dropped 10.0 m/s: cl outside polar data (max cl/clmax 1.20)" in out
    assert summary["climb_speed"] == 12.0  # minimum power among the valid points
    # the fit through the valid points still gives 600 W at 30 m/s
    energy_wmin = summary["cruise_capacity"] * CELL_VOLTAGE * 6 * 60
    assert energy_wmin / summary["endurance_no_sun"][30] == approx(600.0, rel=1e-6)


def test_speed_outside_valid_points_has_no_endurance(aircraft):
    results = sweep(600.0)
    results = results.assign(valid=results.u <= 25)
    summary = assess_solar_performance(results, aircraft, npanels=80)
    assert 30 not in summary["endurance_no_sun"]
    assert 20 in summary["endurance_no_sun"]


def test_points_only_above_the_re_range_are_kept(aircraft, capsys):
    results = sweep(600.0)
    high = results.u >= 25
    results = results.assign(
        valid=~high & (results.u > 10),
        re_in_range=~high & (results.u > 10),
        re_below_range=results.u == 10,
        cl_in_range=True,
    )
    summary = assess_solar_performance(results, aircraft, npanels=80)
    out = capsys.readouterr().out
    assert summary["dropped_speeds"] == [10.0]
    assert "Dropped 10.0 m/s: Re below polar data" in out
    assert summary["high_re_speeds"] == [25.0, 26.0, 27.0, 28.0, 29.0, 30.0]
    assert "Re above polar data" in out
    assert 30 in summary["endurance_no_sun"]


def test_straight_to_elliptical_places_two_cells_per_row_on_the_inner_panel():
    from collections import Counter

    from acdesign.airfoils import Airfoil
    from acdesign.solar_wing import SolarWing

    sw = SolarWing.straight_to_elliptical("mace0", 19, 18, 2, Airfoil.local("SG6041"))
    assert sw.wing.C(0) == approx(0.29)  # two 0.13 m cells and 15 mm at each edge
    rows = Counter(y for _, y in SolarWing.place_panels(sw.wing, chord_gap=sw.chord_gap))
    inner_end = sw.wing.panels[0].b / 2
    assert all(n == 2 for y, n in rows.items() if y + 0.13 <= inner_end)
    assert all(n == 1 for y, n in rows.items() if y + 0.13 > inner_end)
    assert sw.npanels == 2 * sum(rows.values()) == 50


def test_climb_speed_outside_the_sweep_raises(aircraft):
    with pytest.raises(ValueError, match="climb_speed 35"):
        assess_solar_performance(sweep(600.0), aircraft, npanels=80, climb_speed=35.0)


def test_cell_power_can_be_set_per_wing():
    from acdesign.airfoils import Airfoil
    from acdesign.solar_wing import SolarWing

    straight = SolarWing.straight("w", 10, 2, Airfoil.local("SG6041"))
    assert straight.solar_power == approx(2.5 * straight.npanels)
    better = SolarWing(straight.wing, straight.npanels, cell_power=3.0)
    assert better.solar_power == approx(3.0 * straight.npanels)


def test_row_pushed_off_the_tip_by_the_fuselage_joint_is_not_placed():
    from acdesign.solar_wing import SolarWing, pw

    # half span 0.71 m: the row after the joint would start at 0.61 m
    wing = Wing("w", g.P0(), [WingPanel.trapz_crct(1.42, 0.32, 0.32)])
    ys = {y for _, y in SolarWing.place_panels(wing, gap=0.03)}
    assert len(ys) == 4
    assert max(ys) + pw <= wing.b / 2
