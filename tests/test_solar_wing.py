import geometry as g
import numpy as np
import pandas as pd
import pytest
from pytest import approx

from acdesign.aircraft import Aircraft, Wing, WingPanel, Wings
from acdesign.solar_wing import CELL_VOLTAGE, assess_solar_performance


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
