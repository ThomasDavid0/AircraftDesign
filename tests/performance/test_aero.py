
from acdesign.airfoils.polar import UIUCPolar
from acdesign.atmosphere import Atmosphere

from pytest import fixture, approx
import numpy as np
import pandas as pd

from .conftest import op, fd


def test_fuse_drag(op, fd):
    f = fd(op, 0)
    
    assert f["S"] == approx(0.785398,1e-4)
    assert f["re"]==approx(3096098.6, 1)
    assert f["Cd"]==approx(0.00365, 1e-3)

