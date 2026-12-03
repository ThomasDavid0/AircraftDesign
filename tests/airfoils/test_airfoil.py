from acdesign.airfoils.airfoil import Airfoil, InterpolatedAirfoil
import pytest
from geometry import Point

from pathlib import Path

DATA = Path(__file__).parents[1] / "data"


@pytest.fixture
def affile():
    return f"{DATA}/seligdatfile.txt"

@pytest.fixture
def affile2():
    return f"{DATA}/goe222.dat"

def test_parse_selig(affile):
    af = Airfoil.parse_selig(affile)

    assert isinstance(af.points, Point)


def test_parse_the_otherone(affile2):
    af = Airfoil.parse_selig(affile2)
    assert isinstance(af.points, Point)


def test_download():
    af = Airfoil.download("b29root-il")
    assert isinstance(af.points, Point)
    assert len(af.points) == 39

def test_downloaduiuc():
    af = Airfoil.download("clarkv")
    assert isinstance(af.points, Point)
    assert len(af.points) == 33


@pytest.fixture
def foil(affile):
    return Airfoil.parse_selig(affile)


def test_te_thickness(foil):
    assert foil.te_thickness == 0.007


def test_set_te_thickness(foil):
    nfoil = foil.set_te_thickness(0.1)
    assert nfoil.te_thickness == 0.1


def test_chord(foil):
    assert foil.chord == 1

def test_set_chord(foil):
    nfoil = foil.set_chord(10)
    assert nfoil.chord == 10

def test_thickness(foil):
    assert foil.thickness == 0.07735


def test_le_point(foil):
    assert foil.le_point.x == min(foil.points.x)

def test_top_btm_surface(foil):
    tsurf = foil.top_surface
    bsurf = foil.btm_surface
    assert tsurf[-1] == foil.le_point
    assert bsurf[0] == foil.le_point


def test_mean_camber(foil: Airfoil):
    meanc = foil.mean_camber
    assert meanc[0] == foil.le_point
    assert meanc[-1] == foil.te_point

def test_flat_airfoil():
    af = Airfoil.flat()
    assert af.te_point == Point(1,0,0)
    assert af.le_point == Point(0,0,0)

@pytest.fixture
def ifoil():
    return InterpolatedAirfoil.build(
        Airfoil.parse_selig(f"{DATA}/rae101.dat"),
        Airfoil.parse_selig(f"{DATA}/e168.dat"),
        0.5
    )

def test_interpolated_airfoil_points(ifoil: InterpolatedAirfoil):
    pts = ifoil.points
    assert isinstance(pts, Point)
    assert len(pts) == len(ifoil.inbd.points)