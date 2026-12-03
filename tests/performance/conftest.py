from acdesign.performance.operating_point import OperatingPoint
from acdesign.atmosphere import Atmosphere
from pytest import fixture
from acdesign.performance.aero import WingAero, FuseAero
from acdesign.airfoils.polar import UIUCPolar

@fixture
def op():
    return OperatingPoint(Atmosphere.alt(0), 23)

@fixture
def fd():
    return FuseAero(2, 0.125)

@fixture(scope="session")
def wing():
    return WingAero(
        3.205, 
        0.733561, 
        [
            UIUCPolar.local("CLARKYB"),
            UIUCPolar.local("SA7038")
        ],
        [0, 1/3, 1]
    )

