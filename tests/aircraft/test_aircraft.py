import geometry as g
import numpy as np
import pandas as pd
import pytest
from pytest import approx

from acdesign.aircraft import Aircraft, ControlSurface, Wing, WingPanel, Wings
from acdesign.airfoils import Airfoil


@pytest.fixture(scope="module")
def sg6041():
    return Airfoil.local("SG6041")


@pytest.fixture(scope="module")
def sd8020():
    return Airfoil.local("SD8020")


@pytest.fixture
def aircraft(sg6041, sd8020):
    wing = Wing(
        "wing",
        g.P0(),
        [WingPanel.trapz_crct(2.0, 0.3, 0.2, airfoils={0: sg6041, 1: sd8020})],
    ).set_control(ControlSurface("flap", 0.25, 0.25))
    tail = Wing(
        "tail", g.P0(), [WingPanel.trapz_crct(0.6, 0.15, 0.15, airfoils={0: sd8020})]
    ).set_control(ControlSurface("elevator", 0.3, 0.3))
    return Aircraft(
        "test",
        [Wings(g.P0(), [wing]), Wings(g.PX(1.0), [tail])],
        [],
        ref_wing=0,
        reference_point=g.PX(0.1),
        mass=g.Mass.point(2.0),
        yaw_control=None,
    )


def test_trim_uses_named_control_not_position(aircraft):
    # flap is written first, so it is D1; the elevator is D2
    assert aircraft.controls == {"flap": "D1", "elevator": "D2"}
    assert aircraft.trim_commands() == ["d2 pm 0"]


def test_trim_with_missing_control_raises(aircraft):
    aircraft.yaw_control = "rudder"
    with pytest.raises(ValueError, match="rudder"):
        aircraft.trim_commands()


def test_avl_surfaces_include_ydup_images(aircraft):
    names = [f"{w.name}_panel_{i}" for w, i, _ in aircraft.avl_surfaces()]
    assert names == ["wing_panel_0", "wing_panel_0", "tail_panel_0", "tail_panel_0"]


def _strips(surface_id, surface, n=10, chord=0.25, cl=0.5, re=2e5):
    return pd.DataFrame(
        dict(
            surface_id=surface_id,
            surface=surface,
            Chord=chord,
            Area=chord * 0.1,
            cl=np.full(n, cl),
            re=np.full(n, re),
        )
    )


def test_section_coefficients_blend_airfoils_along_span(aircraft, sg6041, sd8020):
    strips = pd.concat(
        [
            _strips(0, "wing_panel_0"),
            _strips(1, "wing_panel_0 (YDUP)"),
            _strips(2, "tail_panel_0"),
            _strips(3, "tail_panel_0 (YDUP)"),
        ],
        ignore_index=True,
    )
    res = aircraft.section_coefficients(strips)
    assert not res.Cd.isna().any()

    root = sg6041.polar.apply(np.array([2e5]), np.array([0.5]), "cl", "oto").Cd.item()
    tip = sd8020.polar.apply(np.array([2e5]), np.array([0.5]), "cl", "oto").Cd.item()
    wing = res.loc[res.surface_id == 0].Cd.to_numpy()
    # strip centres at 5%, 15% ... 95% of the span, equal widths
    y = np.linspace(0.05, 0.95, 10)
    np.testing.assert_allclose(wing, (1 - y) * root + y * tip)
    np.testing.assert_allclose(res.loc[res.surface_id == 1].Cd, wing)


def test_section_coefficients_rejects_airfoil_without_polar(aircraft):
    aircraft.components[0].wings[0].panels[0].airfoils[0] = Airfoil.flat()
    strips = pd.concat(
        [_strips(i, n) for i, n in enumerate(["wing_panel_0", "wing_panel_0 (YDUP)", "tail_panel_0", "tail_panel_0 (YDUP)"])],
        ignore_index=True,
    )
    with pytest.raises(ValueError, match="no polar"):
        aircraft.section_coefficients(strips)


def test_section_coefficients_checks_surface_count(aircraft):
    with pytest.raises(ValueError, match="surfaces"):
        aircraft.section_coefficients(_strips(0, "wing_panel_0"))


def test_airspeed_sweep_grid(aircraft, monkeypatch):
    calls = []

    def fake(atm, u, load_factor, case_name, avl_workspace):
        calls.append((u, case_name))
        return dict(u=u)

    monkeypatch.setattr(aircraft, "calculate_design_point", fake)
    aircraft.airspeed_sweep(None, 9, 12, 1)
    assert calls == [(9, "u_09"), (10, "u_10"), (11, "u_11"), (12, "u_12")]

    calls.clear()
    aircraft.airspeed_sweep(None, 9, 10, 0.5)
    assert [u for u, _ in calls] == approx([9.0, 9.5, 10.0])
    assert len({name for _, name in calls}) == 3


def test_calculate_design_point_needs_propulsion(aircraft):
    with pytest.raises(ValueError, match="propulsion"):
        aircraft.calculate_design_point(None, 20)


def test_dump_avl_writes_airfoil_files_to_workspace(aircraft, tmp_path, monkeypatch):
    import acdesign.environment

    monkeypatch.setattr(acdesign.environment, "AVL_WORKSPACE", str(tmp_path / "default"))
    lines = aircraft.dump_avl(workspace=tmp_path / "ws")
    afiles = {l for l in lines if l.endswith(".dat")}
    assert afiles == {p.name for p in (tmp_path / "ws").glob("*.dat")} == {"SG6041.dat", "SD8020.dat"}
    assert not (tmp_path / "default").exists()


def test_section_coefficients_flag_strips_outside_polar_data(aircraft):
    surfaces = ["wing_panel_0", "wing_panel_0 (YDUP)", "tail_panel_0", "tail_panel_0 (YDUP)"]

    def flags(cl, re):
        strips = pd.concat([_strips(i, n, cl=cl, re=re) for i, n in enumerate(surfaces)], ignore_index=True)
        return aircraft.section_coefficients(strips)

    ok = flags(0.5, 2e5)
    assert ok.valid.all() and ok.re_in_range.all() and ok.cl_in_range.all()
    assert (ok.clmax > 0.8).all()

    stalled = flags(1.3, 2e5)  # above both airfoils' data
    assert not stalled.cl_in_range.any() and stalled.re_in_range.all()
    assert not stalled.valid.any()
    assert (stalled.cl / stalled.clmax).max() > 1.0

    fast = flags(0.5, 1e6)  # above both airfoils' Re range
    assert not fast.re_in_range.any() and fast.cl_in_range.all()
    assert not fast.re_below_range.any()

    slow = flags(0.5, 2e4)  # below both
    assert not slow.re_in_range.any() and slow.re_below_range.all()
