
from acdesign.atmosphere import Atmosphere
from acdesign.performance.aero import WingAero
from pytest import fixture, approx
from acdesign.airfoils.polar import UIUCPolar
from acdesign.performance.operating_point import OperatingPoint
import numpy as np

@fixture
def clarky():
    return UIUCPolar.local("CLARKYB")


@fixture
def s1223():
    return UIUCPolar.local("S1223")


@fixture 
def wing(clarky, s1223):
    return WingAero(3, 1, [clarky],[0, 1])

@fixture
def op():
    return OperatingPoint(Atmosphere.alt(0), 20)

def test_call(wing: WingAero, op: OperatingPoint):

    
    v = np.array([10, 15, 20])
    l = np.array([10, 20])# * 9.81
    ls, vs = np.meshgrid(l, v)
    ls, vs = ls.flatten(), vs.flatten()
    
    res = wing(op.atm, vs, ls, mode="oto")

    np.testing.assert_array_almost_equal(res.lift, ls)

def test_v_min_drag(wing: WingAero, op: OperatingPoint):
    vmin = wing.minimize(lambda row: row.drag, op.atm, np.array([10, 12]) * 9.81)
    # the minimum of a fine sweep (the value comes from the CLARKYB polar)
    v = np.linspace(12, 25, 261)
    sweep = wing(op.atm, v, np.full_like(v, 10 * 9.81), mode="oto")
    assert vmin.fs_v.iloc[0] == approx(v[np.nanargmin(sweep.drag)], abs=0.1)
    # minimum drag speed scales with sqrt(lift)
    assert vmin.fs_v.iloc[1] == approx(vmin.fs_v.iloc[0] * np.sqrt(1.2), rel=0.01)



def test_call_keeps_input_order_and_duplicates(wing: WingAero, op: OperatingPoint):
    v = np.array([20, 10, 20, 15])
    lift = np.array([20, 10, 20, 5])
    res = wing(op.atm, v, lift, mode="oto")
    np.testing.assert_array_equal(res.fs_v, v)
    np.testing.assert_array_almost_equal(res.lift, lift)
