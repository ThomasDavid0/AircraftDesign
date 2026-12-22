import geometry as g
import numpy as np
from pytest import approx, fixture, mark, raises

from acdesign.aircraft.wing import Wing
from acdesign.aircraft.wing_panel import ControlSurface, WingPanel
from acdesign.airfoils.airfoil import Airfoil, InterpolatedAirfoil

from pathlib import Path

DATA = Path(__file__).parents[1] / "data"


def test_create_trapezoidal_panel_geometry():
    wingpanel = WingPanel.trapz_crct(1.0, 0.3, 0.3, 0.25)
    assert wingpanel.b == 1.0
    assert wingpanel.S == 0.3
    assert wingpanel.C(0) == 0.3
    assert wingpanel.C(0.5, value=True) == 0.3
    assert wingpanel.C(1) == 0.3
    assert wingpanel.le(0) == 0
    assert wingpanel.le(1) == 0


def test_get_straight_tapered_panel_hinge_location():
    wingpanel = WingPanel.trapz_crct(
        1.0, 0.3, 0.2, 0.25, control=ControlSurface("flap", 0.2, 0.3, 1.0)
    )

    assert wingpanel.get_xhinge(0.5) == approx(0.75)
    assert wingpanel.get_xhinge(0.0) == approx(0.8)
    assert wingpanel.get_xhinge(1.0) == approx(0.7)


@mark.skip(
    reason="This test will only work with nonzero ct, which is not currently implemented"
)
def test_get_elliptical_panel_hinge_location():
    wingpanel = WingPanel.elliptical_cr(
        1.0, 0.3, 0.1, control=ControlSurface("flap", 0.2, 0.3, 1.0)
    )

    assert wingpanel.get_xhinge(0.0) == approx(0.8)
    assert wingpanel.get_xhinge(1.0) == approx(0.7)


def test_get_exact_airfoil_at_spanwise_location():
    panel = WingPanel.trapz_crct(
        1, 0.3, 0.2, airfoils={0: Airfoil.parse_selig(f"{DATA}/goe222.dat")}
    )
    assert panel.get_airfoil(0.5).name == "GOE 222 (MVA H.33) AIRFOIL"


def test_get_interpolated_airfoil_at_spanwise_location():
    panel = WingPanel.trapz_crct(
        1,
        0.3,
        0.2,
        airfoils={
            0: Airfoil.parse_selig(f"{DATA}/rae101.dat"),
            1: Airfoil.parse_selig(f"{DATA}/e168.dat"),
        },
    )
    af = panel.get_airfoil(0.5)
    assert isinstance(af, InterpolatedAirfoil)
    assert af.inbd.name == "RAE 101 AIRFOIL"
    assert af.otbd.name == "E168  (12.45%)"


def test_wingpanel_create_avl_surface(monkeypatch, tmp_path):
    import acdesign.environment
    monkeypatch.setattr(acdesign.environment, "AVL_WORKSPACE", str(tmp_path))
    wingpanel = WingPanel.trapz_crct(
        1.0, 0.3, 0.2, 0.25, 
        control=ControlSurface("flap", 0.2, 0.3, 1.0),
        airfoils={
            0: Airfoil.parse_selig(f"{DATA}/rae101.dat"),
            1: Airfoil.parse_selig(f"{DATA}/e168.dat"),
        },
    )

    lines = wingpanel.create_avl_surface(name="test_panel")

    assert lines.count("SECTION") == 2
    assert lines.count("CONTROL") == 2
    afiles = [l for l in lines if l.endswith(".dat")]
    assert len(afiles) == 2
    assert not any(" " in f for f in afiles)
    assert sorted(p.name for p in tmp_path.glob("*.dat")) == sorted(afiles)
    

@fixture
def dtwing():
    return Wing(
        "test_wing",
        g.P0(),
        [
            WingPanel.trapz_crct(1.0, 0.3, 0.3, 0.25),
            WingPanel.trapz_crct(1.0, 0.3, 0.2, 0.25),
        ],
    )


def test_get_panel_retrieves_the_correct_panel_and_spanwise_location(dtwing: Wing):
    id, yloc = dtwing.get_panel(0.25)
    assert id == 0
    assert yloc == 0.5

    id, yloc = dtwing.get_panel(0.5)
    assert id == 0
    assert yloc == 1.0

    id, yloc = dtwing.get_panel(0.5, otbd=True)
    assert id == 1
    assert yloc == 0.0

    results = dtwing.get_panel([0, 0.5, 1.0])
    assert results == [(0, 0.0), (0, 1.0), (1, 1.0)]


def test_gets_chord_at_spanwise_location(dtwing: Wing):
    assert dtwing.C(0) == 0.3
    np.testing.assert_array_equal(dtwing.C([0, 0.5, 1.0]), [0.3, 0.3, 0.2])
    np.testing.assert_array_equal(dtwing.C([0, 0.5, 1.0]), [0.3, 0.3, 0.2])


@fixture
def stepwing():
    return Wing(
        "test_wing",
        g.P0(),
        [
            WingPanel.trapz_crct(1.0, 0.3, 0.3, 0.25),
            WingPanel.trapz_crct(1.0, 0.2, 0.2, 0.25),
        ],
    )


def test_gets_chord_at_spanwise_location_stepped(stepwing: Wing):
    assert stepwing.C(0.5) == 0.3

    assert stepwing.C(0.5, otbd=True) == 0.2

@fixture
def neg_tr_panel():
    return WingPanel.trapz_crct(1.0, 0.2, 0.3, 1.00, control=ControlSurface("flap", 0.2, 0.3, -1.0))

def test_neg_tr_tip_le_is_neg_x(neg_tr_panel: WingPanel):
    assert neg_tr_panel.le(1.0) == approx(-0.1)


@fixture
def fullwing():
    return Wing(
        "test_wing",
        g.P0(),
        [
            WingPanel.trapz_crct(1.0, 0.2, 0.3, 1.00),
            WingPanel.trapz_crct(1.0, 0.3, 0.3, 1.00),
            WingPanel.trapz_crct(1.0, 0.3, 0.2, 1.00),
        ],
    )

def test_panel_le_points(fullwing: Wing):
    assert fullwing.le(0) == 0
    assert fullwing.le(0.5) == approx(-0.1)
    assert fullwing.le(1.0) == 0

def test_set_control_keeps_zero_tip_chord_panels():
    wing = Wing(
        "w", g.P0(), [WingPanel.trapz_crct(1.0, 0.3, 0.3), WingPanel.elliptical_cr(0.5, 0.3)]
    ).set_control(ControlSurface("aileron", 0.2, 0.2))
    assert len(wing.panels) == 2
    assert wing.panels[0].control is not None
    assert wing.panels[1].control is None
    # the hinge is finite: tip_prop applies where the control ends, not at the zero chord
    assert wing.panels[0].control.tip_prop == approx(0.2)
    assert wing.panels[0].get_xhinge(1.0) == approx(0.8)


def test_set_control_with_no_panel_to_carry_it_raises():
    wing = Wing("w", g.P0(), [WingPanel.elliptical_cr(0.5, 0.3)])
    with raises(ValueError, match="aileron"):
        wing.set_control(ControlSurface("aileron", 0.2, 0.2))


def test_chord_at_tip_with_otbd():
    wing = Wing("w", g.P0(), [WingPanel.trapz_crct(1.0, 0.3, 0.3), WingPanel.trapz_crct(1.0, 0.3, 0.1)])
    assert wing.C(1.0, otbd=True) == approx(0.1)
    assert wing.get_panel(1.0, otbd=True) == (1, approx(1.0))


def test_te_point_is_aft_of_le():
    panel = WingPanel.trapz_crct(1.0, 0.3, 0.2)
    assert panel.te_point(1.0).x[0] == approx(panel.le(1.0) + 0.2)


def test_get_airfoil_with_unsorted_and_offset_stations():
    a = Airfoil.parse_selig(f"{DATA}/rae101.dat")
    b = Airfoil.parse_selig(f"{DATA}/e168.dat")
    panel = WingPanel.trapz_crct(1.0, 0.3, 0.3, airfoils={1.0: b, 0.5: a})
    assert panel.get_airfoil(0.2) is a  # inboard of the first station
    assert panel.get_airfoil(1.0) is b
    mid = panel.get_airfoil(0.75)
    assert isinstance(mid, InterpolatedAirfoil)
    assert mid.prop == approx(0.5)


def test_avl_surface_camber_not_counted_twice(tmp_path):
    from acdesign.atmosphere import Atmosphere

    panel = WingPanel.trapz_crct(2.0, 0.3, 0.3, airfoils={0: Airfoil.local("SG6041")})
    lines = panel.create_avl_surface(
        name="w", atm=Atmosphere.alt(6000), u=15, workspace=tmp_path
    )
    sections = [lines[i + 1].split() for i, l in enumerate(lines) if l == "SECTION"]
    claf = [float(lines[i + 1]) for i, l in enumerate(lines) if l == "CLAF"]
    # camber comes from the AFILE, so no -alpha0 incidence on top of it
    assert lines.count("AFILE") == 2
    assert all(float(s[4]) == 0.0 for s in sections)
    # the polar still sets the lift slope
    assert all(c != 1.0 for c in claf)


def test_avl_lift_slope_is_blended_between_airfoil_stations(tmp_path):
    from acdesign.atmosphere import Atmosphere

    panel = WingPanel.trapz_crct(
        2.0, 0.3, 0.3, ribs=[0, 0.25, 1],
        airfoils={0: Airfoil.local("SG6041"), 1: Airfoil.local("SD8020")},
    )
    lines = panel.create_avl_surface(name="w", atm=Atmosphere.alt(0), u=10, workspace=tmp_path)
    root, mid, tip = (float(lines[i + 1]) for i, l in enumerate(lines) if l == "CLAF")
    assert root != tip
    assert mid == approx(0.75 * root + 0.25 * tip, abs=2e-3)  # AVL lines have 3 decimals
