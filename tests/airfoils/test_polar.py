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
    assert np.all(res.columns == ["alpha", "Cl", "Cm", "re", "pre_stall"])


@fixture
def s1223():
    return UIUCPolar.local("S1223")

@pytest.mark.xfail(
    strict=True,
    reason="degree 4 polyfit is ~5% off the S1223 data, see performance_pipeline_review.md 2.3",
)
def test_alpha_to_cl(s1223):
    assert s1223.alpha_to_cl.grid(122600, 1.53).values.item() == approx(
        s1223.lift.loc[
            np.logical_and(s1223.lift.alpha==1.53, s1223.lift.re==122600), :
        ].Cl.item(),
        1e-2
    )
    assert s1223.alpha_to_cl.grid(122600, np.mean([1.53, 2.57])).values.item() == approx(np.mean([1.204,1.297]), 1e-5)

    assert not np.isnan(s1223.alpha_to_cl.grid([6e9, 1.53]))[0]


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
