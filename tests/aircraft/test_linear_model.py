import shutil
from pathlib import Path

import geometry as g
import numpy as np
import pandas as pd
import pytest
from pytest import approx

from acdesign.aircraft import COARSE, Aircraft, AVLPanelling, ControlSurface, Wing, WingPanel, Wings
from acdesign.aircraft.linear_model import lagrange_weights
from acdesign.airfoils import Airfoil
from acdesign.atmosphere import Atmosphere
from acdesign.environment import AVL_PROGRAM

needs_avl = pytest.mark.skipif(
    shutil.which(AVL_PROGRAM) is None and not Path(AVL_PROGRAM).is_file(),
    reason=f"AVL not found at {AVL_PROGRAM}",
)


@pytest.fixture(scope="module")
def aircraft():
    sg6041 = Airfoil.local("SG6041")
    sd8020 = Airfoil.local("SD8020")
    wing = Wing(
        "wing",
        g.P0(),
        [WingPanel.trapz_crct(1.5, 0.3, 0.2, airfoils={0: sg6041})],
    ).set_control(ControlSurface("flap", 0.25, 0.25))
    tail = Wing(
        "tail", g.P0(), [WingPanel.trapz_crct(0.4, 0.15, 0.15, airfoils={0: sd8020})]
    ).set_control(ControlSurface("elevator", 0.3, 0.3))
    return Aircraft(
        "test",
        [Wings(g.P0(), [wing]), Wings(g.PX(0.9), [tail])],
        [],
        ref_wing=0,
        reference_point=g.PX(0.08),
        mass=g.Mass.point(1.5),
        yaw_control=None,
    )


def test_lagrange_weights_reproduce_a_polynomial():
    nodes = np.array([0.0, 0.4, 0.8, 1.2])
    x = np.array([0.1, 0.55, 1.1, 1.5])
    f = lambda c: 0.3 - 2 * c + c**2 - 0.5 * c**3  # noqa: E731
    w = lagrange_weights(x, nodes)
    assert w.sum(axis=1) == approx(np.ones(len(x)))
    assert w @ f(nodes) == approx(f(x))


def test_dump_avl_uses_the_panelling(aircraft, tmp_path):
    lines = aircraft.dump_avl(workspace=tmp_path, panelling=AVLPanelling(5, 1.0, 7, 2.0))
    assert [lines[i + 2] for i, l in enumerate(lines) if l == "SURFACE"] == ["5 1.000 7 2.000"] * 2
    default = aircraft.dump_avl(workspace=tmp_path)
    assert [default[i + 2] for i, l in enumerate(default) if l == "SURFACE"] == ["12 1.000 20 1.000"] * 2


def test_section_coefficients_of_stacked_cases_match_one_at_a_time(aircraft):
    def strips(cl, re):
        return pd.concat(
            [
                pd.DataFrame(dict(
                    surface_id=i, surface=name, Chord=np.linspace(0.3, 0.2, 6),
                    Area=0.03, cl=np.full(6, cl), re=np.full(6, re),
                ))
                for i, name in enumerate(
                    ["wing_panel_0", "wing_panel_0 (YDUP)", "tail_panel_0", "tail_panel_0 (YDUP)"]
                )
            ],
            ignore_index=True,
        )

    cases = [(0.5, 1.5e5), (0.8, 1e5)]
    one = [aircraft.section_coefficients(strips(*c)) for c in cases]
    stacked = aircraft.section_coefficients(
        pd.concat([strips(*c).assign(case=i) for i, c in enumerate(cases)], ignore_index=True)
    )
    for i, df in enumerate(one):
        got = stacked.loc[stacked.case == i, ["alpha_2d", "Cm", "Cd"]].to_numpy()
        assert got == approx(df.loc[:, ["alpha_2d", "Cm", "Cd"]].to_numpy(), nan_ok=True)
        assert not np.isnan(got).all()


@needs_avl
def test_linear_model_matches_calculate_drag(aircraft, tmp_path):
    atm = Atmosphere.alt(0)
    u = 11.0
    # same panelling and lift slopes: only the interpolation in CL differs
    model = aircraft.linear_model(atm, u, panelling=aircraft.panelling, avl_workspace=tmp_path / "lin")
    assert model.converged.all()
    fast = model.drag(atm, [u]).iloc[0]
    full = aircraft.calculate_drag(atm, u, avl_workspace=tmp_path / "full")
    assert fast.cl_req == approx(full["cl_req"])
    assert fast.alpha == approx(full["alpha"], abs=0.02)
    assert fast.induced_cd == approx(full["induced_cd"], rel=0.01)
    assert fast.profile_cd == approx(full["profile_cd"], rel=0.002)
    assert fast.valid == full["valid"] and fast.in_model_range


@needs_avl
def test_fast_sweep_is_close_to_the_full_sweep(aircraft, tmp_path):
    atm = Atmosphere.alt(0)
    fast = aircraft.linear_model(atm, 12.0, avl_workspace=tmp_path / "lin").drag(atm, [10.0, 14.0])
    assert fast.columns[: len(["case", "u"])].tolist() == ["case", "u"]
    for row in fast.itertuples():
        full = aircraft.calculate_drag(atm, row.u, avl_workspace=tmp_path / f"full_{row.u:.0f}")
        assert row.cd == approx(full["cd"], rel=0.01)


@needs_avl
def test_cl_outside_the_nodes_is_flagged(aircraft, tmp_path):
    atm = Atmosphere.alt(0)
    model = aircraft.linear_model(
        atm, 12.0, cl_nodes=[0.3, 0.6, 0.9], panelling=COARSE, avl_workspace=tmp_path
    )
    df = model.drag(atm, [12.0, 30.0])  # CL about 0.5 and 0.08
    assert df.in_model_range.tolist() == [True, False]
    assert not df.valid.iloc[1]
