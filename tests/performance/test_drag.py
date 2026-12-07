import numpy as np
import pytest
from pytest import approx

from acdesign.atmosphere import Atmosphere
from acdesign.performance.aero import FuseAero
from acdesign.performance.drag import (
    CLEAN,
    TRIPPED,
    DragItem,
    FlightCalibration,
    SurfaceCondition,
    combine_ranges,
)


def test_fixed_item_drag_area_counts_parts():
    item = DragItem("antennas", 0.0004, low=0.5, high=2.0, n=2)
    assert item.drag_area(Atmosphere.alt(0), 15.0) == approx(0.0008)
    assert item.key == "antennas"


def test_body_item_matches_fuseaero():
    atm = Atmosphere.alt(0)
    item = DragItem.body("pod", 0.8, 0.16)
    body = FuseAero.raymers_form_factor(0.8, 0.16)(atm, 15.0, 0.05).iloc[0]
    assert item.drag_area(atm, 15.0, 0.05) == approx(body.S * body.Cd)
    assert item.source


def test_cylinder_is_cd_times_frontal_area():
    item = DragItem.cylinder("whip", 0.006, 0.06, n=2, cd=1.0)
    assert item.drag_area(Atmosphere.alt(0), 15.0) == approx(2 * 0.006 * 0.06)


def test_junction_drag_follows_hoerner():
    t, t_c = 0.03, 0.10
    item = DragItem.junctions("wing", t, t_c, n=4)
    assert item.estimate == approx(t**2 * (0.75 * t_c - 0.0003 / t_c**2))
    assert item.drag_area(Atmosphere.alt(0), 15.0) == approx(4 * item.estimate)
    # thin sections come out negative in the formula: no junction drag, not thrust
    assert DragItem.junctions("thin", 0.01, 0.06, n=2).estimate == 0.0


def test_control_gaps_scale_with_spanned_area():
    assert DragItem.control_gaps("gaps", 0.5).estimate == approx(0.0002 * 0.5)
    swept = DragItem.control_gaps("gaps", 0.5, sweep=np.radians(60)).estimate
    assert swept == approx(0.0002 * 0.25 * 0.5)


def test_item_key_is_a_column_slug():
    assert DragItem("Pitot/vane pole", 0.0001).key == "pitot_vane_pole"


@pytest.mark.parametrize("low, high", [(1.2, 1.5), (0.5, 0.9), (-0.1, 1.0)])
def test_range_must_contain_the_likely_value(low, high):
    with pytest.raises(ValueError):
        DragItem("bad", 0.001, low=low, high=high)
    with pytest.raises(ValueError):
        SurfaceCondition("bad", low=low, high=high)


def test_surface_conditions():
    assert CLEAN.name == "clean" and TRIPPED.name == "tripped"
    assert TRIPPED.low < 1 < TRIPPED.high and TRIPPED.source


def test_flight_calibration_defaults_to_zero():
    cal = FlightCalibration()
    assert (cal.cd, cal.low, cal.high) == (0.0, 0.0, 0.0)
    fitted = FlightCalibration(0.005, low=0.001, high=0.010, source="Sep glides")
    assert (fitted.low, fitted.high) == (0.001, 0.010)
    assert FlightCalibration(0.004).high == 0.004
    with pytest.raises(ValueError):
        FlightCalibration(0.005, low=0.006)


def test_ranges_combine_root_sum_square():
    low, high = combine_ranges(1.0, [(0.3, 0.0), (0.4, 0.12), (0.0, 0.05)])
    assert low == approx(1.0 - 0.5)
    assert high == approx(1.0 + 0.13)
    assert combine_ranges(2.0, []) == (2.0, 2.0)
