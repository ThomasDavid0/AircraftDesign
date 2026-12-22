import pytest
from pytest import fixture, approx

from acdesign.airfoils.polar import LFTDRGParser, UIUCPolar, _list_uiucurl, uiuc_airfoils
import numpy as np
import pandas as pd
import xarray as xr
import geometry as g

from pathlib import Path

HERE = Path(__file__).parent

def test_read_next_re_table_lft():
    with open(f'{HERE}/S1223.LFT', "r") as f:
        lftp = LFTDRGParser(f)
        re = lftp.read_next_re_table()
    assert isinstance(re, pd.DataFrame)
    assert np.all(re.re == 61000)
    assert not np.all(re.pre_stall == 1)


def test_read_next_re_table_drg_single_entry():
    with open(f'{HERE}/CLARKYB.DRG', "r") as f:
        lftp = LFTDRGParser(f)
        [f.readline() for _ in range(48)]
        re = lftp.read_next_re_table()
    assert isinstance(re, pd.DataFrame)
    assert np.all(re.re == 99000)
    assert np.all(re.pre_stall == 1)


def test_read_next_re_table_drg():
    with open(f'{HERE}/S1223.DRG', "r") as f:
        lftp = LFTDRGParser(f)

        re = lftp.read_next_re_table()
    assert isinstance(re, pd.DataFrame)
    assert np.all(re.re == 100600)
    assert np.all(re.pre_stall == 1)



def test_read_all():
    with open(f'{HERE}/S1223.LFT', "r") as f:
        lftp = LFTDRGParser(f)
        res = lftp.read_all()
    
    assert isinstance(res, pd.DataFrame)
    assert np.all(res.columns == ["alpha", "Cl", "Cm", "re", "pre_stall", "to_clmax"])


@fixture
def s1223():
    return UIUCPolar.local("S1223")

def test_mappings_reproduce_the_measured_points():
    sg6041 = UIUCPolar.local("SG6041")
    drag = sg6041.drag.loc[sg6041.drag.to_clmax]
    np.testing.assert_allclose(sg6041.cl_to_cd.oto(drag.re, drag.Cl), drag.Cd, rtol=1e-12)
    lift = sg6041.pslift
    np.testing.assert_allclose(sg6041.alpha_to_cl.oto(lift.re, lift.alpha), lift.Cl, rtol=1e-12)


def test_interpolation_between_points_stays_between_them():
    # PCHIP does not overshoot: between two measured points the result lies
    # between their values, unlike the old degree-4 fit
    sg6041 = UIUCPolar.local("SG6041")
    table = sg6041.drag.loc[sg6041.drag.to_clmax & (sg6041.drag.re == sg6041.drag.re.min())]
    cl, cd = table.Cl.to_numpy(), table.Cd.to_numpy()
    mid = (cl[:-1] + cl[1:]) / 2
    res = sg6041.cl_to_cd.oto(np.full_like(mid, table.re.iloc[0]), mid)
    assert np.all(res >= np.minimum(cd[:-1], cd[1:]) - 1e-12)
    assert np.all(res <= np.maximum(cd[:-1], cd[1:]) + 1e-12)


def test_re_interpolation_is_linear_in_log_re():
    sg6041 = UIUCPolar.local("SG6041")
    res = np.sort(sg6041.drag.re.unique())[:2]
    cds = sg6041.cl_to_cd.oto(res, [0.5, 0.5])
    mid = np.sqrt(res[0] * res[1])  # halfway in log(Re)
    assert sg6041.cl_to_cd.oto(mid, 0.5)[0] == approx(cds.mean(), rel=1e-12)


def test_outside_the_data_is_nan_and_re_is_clipped():
    sg6041 = UIUCPolar.local("SG6041")  # drag data stops at Cl 1.14 at Re 1e5
    assert np.isnan(sg6041.cl_to_cd.oto(1e5, 1.3)[0])
    assert np.isnan(sg6041.cl_to_cd.oto(1.25e5, 1.15)[0])  # blends the 1e5 table
    assert not np.isnan(sg6041.cl_to_cd.oto(1.5e5, 1.15)[0])  # exactly on a table
    assert sg6041.cl_to_cd.oto(5e4, 0.5)[0] == sg6041.cl_to_cd.oto(sg6041.drag.re.min(), 0.5)[0]
    res = sg6041.apply(np.array([2e5]), np.array([1.3]), "cl", "oto")
    assert np.isnan(res.Cd.item()) and not res.valid.item()


def test_linear_approximation_is_a_line_through_the_data(s1223):
    sg6041 = UIUCPolar.local("SG6041")
    alpha0, dclda = sg6041.linear_approximation(np.array([1e5, 3e5]))
    assert np.all((alpha0 < 0) & (alpha0 > -5))
    assert np.all((np.degrees(dclda) > 4) & (np.degrees(dclda) < 9))
    # a line through several points: CLAF near thin-airfoil theory at every
    # table, not the scatter of two points
    for polar in (sg6041, UIUCPolar.local("SG6041T")):
        res = np.sort(polar.pslift.re.unique())
        claf = np.degrees(polar.linear_approximation(res)[1]) / (2 * np.pi)
        assert np.all((claf > 0.85) & (claf < 1.2))
    # the S1223 lift data at Re 61k start at Cl 0.04
    with pytest.raises(ValueError, match="do not cover Cl 0"):
        s1223.linear_approximation(61000, cl_range=(0.0, 0.5))
    s1223.linear_approximation(2e5, cl_range=(0.0, 0.5))  # the higher-Re tables do
    with pytest.raises(ValueError, match="do not cover Cl -0.3"):
        s1223.linear_approximation(2e5)


def test_lookup(s1223):
    df = s1223.lookup([100000, 150000, 200000], [0.1,0.2,0.8])


    assert isinstance(df, pd.DataFrame)

def test_lookup_sweep(s1223):
    df = s1223.lookup(150000, "sweep")

    assert isinstance(df, pd.DataFrame)

def test_download():
    clarky = UIUCPolar.local("CLARKYB")
    assert isinstance(clarky, UIUCPolar)

def test_list_uiuc():
    airfoils = _list_uiucurl(1)
    assert "BE50" in airfoils

def test_uiuc_airfoils():
    assert "CLARKYB" in uiuc_airfoils()


def test_get_cd(s1223):
    cds = s1223.cl_to_cd.grid(150000, 0.5)
    assert isinstance(cds, xr.DataArray)
    assert cds.shape == (1,1)
    cds = s1223.cl_to_cd.grid(np.array([100000, 200000]), 0.5)
    assert isinstance(cds, xr.DataArray)
    assert cds.shape == (2,1)
    cds = s1223.cl_to_cd.grid(150000, np.array([0.0, 0.5, 1.0]))
    assert isinstance(cds, xr.DataArray)
    assert cds.shape == (1,3)

    cds = s1223.cl_to_cd.grid(np.linspace(50000, 100000, 4), np.array([0.0, 0.5, 1.0]))
    assert isinstance(cds, xr.DataArray)
    assert cds.shape == (4,3)



def test_get_cd_re_out_of_range(s1223):
    cd1 = s1223.cl_to_cd.grid([5000, s1223.minre], 0.5)
    assert 5000 in cd1.to_dataframe("cd").reset_index().re.to_list()
    
    pass

def test_get_cd_oto(s1223):
    cd1 = s1223.cl_to_cd.oto(np.linspace(50000,100000,4), np.linspace(0,1,4))
    assert cd1.shape == (4,)



def test_load_geometry(s1223: UIUCPolar):
    from acdesign.airfoils import Airfoil
    af = Airfoil.from_polar(s1223)
    assert af.name == "S1223"
    assert af.polar is s1223
    assert isinstance(af.points, g.Point)

def test_pre_stall_skips_negative_stall_and_handles_no_stall():
    from acdesign.airfoils.polar import LFTDRGParser
    # negative stall at the start, then linear, then stall
    cl = np.array([-0.2, -0.4, -0.3, 0.0, 0.3, 0.6, 0.9, 1.1, 1.0, 0.8])
    np.testing.assert_array_equal(
        LFTDRGParser.pre_stall(cl), [False, True, True, True, True, True, True, True, True, False]
    )
    # Cl never falls: everything is attached
    assert LFTDRGParser.pre_stall(np.linspace(-0.5, 1.0, 8)).all()


def test_merge_repeat_runs_keeps_distinct_re():
    df = pd.DataFrame(dict(re=[30500, 39100, 99500, 100500, 200000]))
    merged = UIUCPolar.merge_repeat_runs(df).re.tolist()
    assert merged == [30500, 39100, 100000, 100000, 200000]


def test_apply_alpha_mode(s1223):
    res = s1223.apply(np.array([2e5]), np.array([4.0]), "alpha", "oto")
    assert res.alpha.item() == 4.0
    assert 0 < res.Cl.item() < 2.5


def test_oto_flags_points_outside_the_data():
    sg6041 = UIUCPolar.local("SG6041")  # Re 1e5-5e5, Cl up to 1.14 at Re 1e5
    res = sg6041.apply(
        np.array([2e5, 2e5, 1e6, 5e4, 1.25e5]),
        np.array([0.5, 1.3, 0.5, 0.5, 1.15]),
        "cl",
        "oto",
    )
    assert res.re_in_range.tolist() == [True, True, False, False, True]
    assert res.re_below_range.tolist() == [False, False, False, True, False]
    # at 1.25e5 the result blends the 1e5 table, whose data stops at Cl 1.14
    assert res.in_data_range.tolist() == [True, False, True, True, False]
    assert res.valid.tolist() == [True, False, False, False, False]


def test_oto_flags_in_alpha_mode():
    sg6041 = UIUCPolar.local("SG6041")
    res = sg6041.apply(np.array([2e5, 2e5]), np.array([2.0, 20.0]), "alpha", "oto")
    assert res.valid.tolist() == [True, False]


def test_clmax_interpolates_peak_cl():
    sg6041 = UIUCPolar.local("SG6041")
    peaks = sg6041.lift.groupby("re").Cl.max()
    np.testing.assert_allclose(sg6041.clmax(peaks.index), peaks.to_numpy())
    assert sg6041.clmax(1e4)[0] == peaks.iloc[0]  # clipped, not extrapolated


def test_drag_rows_that_disagree_with_their_wake_survey_are_dropped():
    from acdesign.airfoils.polar import LFTDRGParser

    df = pd.DataFrame(
        dict(
            alpha=[0.3, 1.9, 6.0],
            Cl=[0.29, 0.41, 0.925],
            Cd=[0.0139, 0.0169, 0.0128],
            scd0=[0.0136, 0.0168, 0.1918],
            scd1=[0.0139, 0.0168, 0.2046],
            scd2=[0.0141, 0.0169, 0.0128],
            scd3=[0.0140, 0.0172, 0.0124],
            re=144195.0,
        )
    )
    assert LFTDRGParser.drop_inconsistent_rows(df).Cl.tolist() == [0.29, 0.41]
    # tables without a spanwise survey (all zero) are kept as they are
    no_survey = df.assign(scd0=0.0, scd1=0.0, scd2=0.0, scd3=0.0)
    assert len(LFTDRGParser.drop_inconsistent_rows(no_survey)) == 3


def test_sg6041t_bad_repeat_point_is_gone():
    sg6041t = UIUCPolar.local("SG6041T")
    low_re = sg6041t.drag.loc[sg6041t.drag.re < 2e5]
    assert len(low_re) == 12 and 0.925 not in low_re.Cl.tolist()


def _fake_uiuc(monkeypatch, files):
    """Serve files, a dict of the end of a UIUC url to its text; anything else is a 404."""
    import io
    import urllib.error
    import urllib.request

    def urlopen(url, timeout=None):
        assert timeout is not None
        for end, text in files.items():
            if url.endswith(end):
                return io.BytesIO(text.encode())
        raise urllib.error.HTTPError(url, 404, "Not Found", None, None)

    monkeypatch.setattr(urllib.request, "urlopen", urlopen)


def test_download_polar_searches_the_volumes(monkeypatch):
    from acdesign.airfoils.polar import getresource

    files = {
        f"vol3/SG6041.{ext}": getresource(f"uiuc/SG6041.{ext}").read_text() for ext in ("LFT", "DRG")
    }
    _fake_uiuc(monkeypatch, files)
    polar = UIUCPolar.download("SG6041")
    assert polar.name == "SG6041"
    pd.testing.assert_frame_equal(polar.drag, UIUCPolar.local("SG6041").drag)


def test_download_of_a_missing_polar_raises(monkeypatch):
    _fake_uiuc(monkeypatch, {})
    with pytest.raises(FileNotFoundError, match="NOTANAIRFOIL"):
        UIUCPolar.download("NOTANAIRFOIL")
