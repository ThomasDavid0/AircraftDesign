import numpy as np
import pandas as pd
from pytest import approx

from acdesign.atmosphere import Atmosphere


def test_resource():
    assert isinstance(Atmosphere.atm, pd.DataFrame)


def test_alt():
    atm = Atmosphere.alt(0)
    assert isinstance(atm, Atmosphere)
    assert atm.T == 288.15

    atm = Atmosphere.alt(250)
    assert atm.T == np.mean([Atmosphere.atm.loc[0,"T"], Atmosphere.atm.loc[500,"T"]])

    assert Atmosphere.alt(0).rho == approx(1.225, 1e-4)

def test_mu_varies_with_altitude():
    # dynamic viscosity from the table's kinematic viscosity, not a constant
    assert Atmosphere.alt(0).mu == approx(1.79e-5, rel=1e-2)
    atm = Atmosphere.alt(6000)
    assert atm.mu == approx(atm.v * 1e-5 * atm.rho)
    assert atm.mu == approx(1.595e-5, rel=1e-2)  # Sutherland's law at 249.2 K
    assert Atmosphere.alt(6000).mu < Atmosphere.alt(0).mu


def test_mu_used_for_reynolds_number():
    from acdesign.performance.operating_point import OperatingPoint

    atm = Atmosphere.alt(6000)
    op = OperatingPoint(atm, 20)
    assert op.re(0.5) == approx(atm.rho * 20 * 0.5 / atm.mu)
