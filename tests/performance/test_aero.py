

from pytest import approx
import numpy as np



def test_fuse_drag(op, fd):
    f = fd(op.atm, op.V, 0).iloc[0]

    assert f["S"] == approx(0.785398, 1e-4)
    assert f["re"] == approx(3096098.6, 1e-3)
    # Schlichting flat plate 0.00365 x form factor 1.2, plus a little crossflow
    # drag at the -2 deg setting angle
    assert f["Cd"] == approx(0.00365 * 1.2, 1e-2)


def test_fuse_crossflow_follows_alpha_sign(op, fd):
    up = fd(op.atm, op.V, np.radians(12)).iloc[0]
    down = fd(op.atm, op.V, np.radians(-8)).iloc[0]  # same angle either side of the setting angle
    assert up.Cl == approx(-down.Cl)
    assert up.Cd == approx(down.Cd)
    assert up.Cd > up.Cd0

