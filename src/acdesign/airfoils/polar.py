import urllib.request
from collections import namedtuple
from importlib.resources import files
from io import TextIOWrapper
from itertools import chain
from typing import Literal
from urllib.error import HTTPError

import numpy as np
import numpy.typing as npt
import pandas as pd
import xarray as xr
from bs4 import BeautifulSoup
from loguru import logger
from functools import partial

all_resources = files("acdesign.data")


def getresource(name: str):
    return all_resources / name


class LFTDRGParser:
    def __init__(self, f: TextIOWrapper):
        self.f = f

    def read_all(self) -> pd.DataFrame:
        res = []
        while True:
            re = self.read_next_re_table()
            if re is None:
                break
            else:
                res.append(re)
        return pd.concat(res)

    def read_next_re_table(self) -> pd.DataFrame:
        for line in self.f:
            if "Average Reynolds #:" in line:
                re = float(self.f.readline().strip())
                break
        else:
            return None

        assert "Number of angles of attack:" in self.f.readline()
        n = int(self.f.readline().strip())

        headings = [h.strip() for h in self.f.readline().strip().split("/")]

        rows = [self.f.readline().strip().split() for _ in range(n)]

        if ">>>" in headings[-1]:
            headings = headings[:-1] + [f"scd{i}" for i in range(len(rows[0]) - 3)]

        df = LFTDRGParser.drop_inconsistent_rows(
            pd.DataFrame(rows, columns=headings).astype("float").assign(re=re)
        )

        return df.assign(pre_stall=LFTDRGParser.pre_stall(df.Cl.to_numpy()))

    @staticmethod
    def drop_inconsistent_rows(df: pd.DataFrame, rtol: float = 0.5) -> pd.DataFrame:
        """Drop drag rows whose Cd is more than rtol away from the mean of their own
        spanwise wake-rake Cds (scd columns), where those were measured (non-zero).
        Such a row is a bad survey, e.g. the repeat point at the end of the
        SG6041T Re 144k table (Cd 0.0128 against spanwise 0.012-0.205)."""
        scd = [c for c in df.columns if c.startswith("scd")]
        if not scd or "Cd" not in df:
            return df
        spanwise = df[scd]
        mean = spanwise.mean(axis=1)
        bad = (spanwise > 0).all(axis=1) & ((df.Cd - mean).abs() > rtol * mean)
        if bad.any():
            logger.info(
                f"Dropping {int(bad.sum())} drag row(s) at Re {df.re.iloc[0]:.0f} whose Cd "
                f"disagrees with the spanwise Cds: Cl {df.Cl[bad].round(3).tolist()}"
            )
        return df.loc[~bad].reset_index(drop=True)

    @staticmethod
    def pre_stall(cl: npt.NDArray) -> npt.NDArray:
        """Mask of the attached-flow part of one table, ordered by increasing alpha:
        from the lowest Cl before the peak (the end of any negative stall) to the
        first point where Cl falls after it (included). All points after the start
        if Cl never falls."""
        if len(cl) < 2:
            return np.ones(len(cl), dtype=bool)
        i_start = int(np.argmin(cl[: int(np.argmax(cl)) + 1]))
        falling = np.flatnonzero(np.gradient(cl) < 0)
        falling = falling[falling > i_start]
        i_stall = int(falling[0]) if len(falling) else len(cl) - 1
        idx = np.arange(len(cl))
        return (idx >= i_start) & (idx <= i_stall)


class UIUCPolar:
    def __init__(self, name: str, lift: pd.DataFrame, drag: pd.DataFrame):
        self.name = name
        self.lift = UIUCPolar.merge_repeat_runs(lift).reset_index(drop=True)
        self.drag = UIUCPolar.merge_repeat_runs(drag).reset_index(drop=True)

        self.res = self.drag.re.unique()

        self.pslift = self.lift.loc[self.lift.pre_stall]

        self.cl_to_cd = UIUCPolar.create_mapping(self.drag, "Cl", "Cd", 4)
        self.alpha_to_cl = UIUCPolar.create_mapping(self.pslift, "alpha", "Cl", 4)
        self.cl_to_cm = UIUCPolar.create_mapping(self.pslift, "Cl", "Cm", 4)
        self.alpha_to_cm = UIUCPolar.create_mapping(self.pslift, "alpha", "Cm", 4)
        self.cl_to_alpha = UIUCPolar.create_mapping(self.pslift, "Cl", "alpha", 4)

    @staticmethod
    def merge_repeat_runs(df: pd.DataFrame, rtol: float = 0.05) -> pd.DataFrame:
        """Give tables whose Re are within rtol of each other (repeat runs at one
        nominal Re) their mean Re, so they are fitted together. Tables at different
        Re keep their own value."""
        res = np.sort(df.re.unique())
        groups = [[res[0]]]
        for re in res[1:]:
            if re <= groups[-1][0] * (1 + rtol):
                groups[-1].append(re)
            else:
                groups.append([re])
        nominal = {re: float(np.mean(g)) for g in groups for re in g}
        return df.assign(re=df.re.map(nominal))

    def alpha_zero_lift(self, re: npt.ArrayLike):
        res = self.apply(re, np.zeros_like(re), mode="cl", mapping="oto")

        return res.alpha.to_numpy()

    def dclda_cl0(self, re: npt.ArrayLike, cl1: float=0.25):
        results = self.apply(re, np.zeros_like(re), mode="cl", mapping="oto")
        results_offset = self.apply(re, np.full_like(re, cl1), mode="cl", mapping="oto")

        return cl1 / (results_offset.alpha - results.alpha).to_numpy()

    def linear_approximation(self, re: npt.ArrayLike, cl1: float=0.5):
        alpha0 = self.alpha_zero_lift(re)
        dclda = self.dclda_cl0(re, cl1)

        return alpha0, dclda

    @staticmethod
    def create_mapping(df: pd.DataFrame, source_col: str, target_col: str, degree=4):
        gb = df.groupby("re")
        polys = {
            re: partial(
                np.polyval, np.polyfit(grp[source_col], grp[target_col], deg=degree)
            )
            for re, grp in gb
            if len(grp) > degree
        }
        if not polys:
            raise ValueError(f"No Re table has more than {degree} points to fit")
        res = np.array(sorted(polys))
        # measured range of the input at each fitted Re
        input_min = np.array([gb.get_group(re)[source_col].min() for re in res])
        input_max = np.array([gb.get_group(re)[source_col].max() for re in res])

        def grid_mapping(
            re, input, coords: dict[str, npt.ArrayLike] | None = None
        ) -> xr.DataArray:
            """
            This will create a grid, x re, y input, z output
            if re and input are 2d arrays, the first column is the re or input value,
            the subseqsequent columns are values to tag onto the output array"""

            coords = coords if coords else {source_col: input, "re": re}
            coords = {k: np.atleast_1d(v) for k, v in coords.items()}

            re = np.atleast_1d(re)
            _re = np.clip(re, res.min(), res.max())  # the res we want to get cd at
            parm = np.atleast_1d(input)

            outputs = np.array(
                [polys[rei](parm) for rei in res]
            )  # the cds for each available poly

            results = np.array(
                [np.interp(_re, res, _outputs) for _outputs in outputs.T]
            )  # interpolate between the polys
            return xr.DataArray(
                np.atleast_2d(results),
                dims=list(coords.keys()),
                coords=coords,
            ).T

        def one_to_one_mapping(re: npt.NDArray, input: npt.NDArray) -> npt.NDArray:
            re = np.atleast_1d(re)
            input = np.atleast_1d(input)
            assert np.ndim(re) == 1, "re must be 1d array or scalar"
            assert np.ndim(input) == 1, "input must be 1d array or scalar"
            assert len(re) == len(input), "re and input must be same length"

            _re = np.clip(re, res.min(), res.max())
            outputs = np.array(
                [polys[rei](input) for rei in res]
            )  # the outputs for each available poly
            results = np.array(
                [np.interp(rei, res, _outputs) for (rei, _outputs) in zip(_re, outputs.T)]
            )  # interpolate between the polys

            return results.reshape(re.shape)

        def in_range(
            re: npt.ArrayLike, input: npt.ArrayLike
        ) -> tuple[npt.NDArray, npt.NDArray, npt.NDArray]:
            """Where the mappings above are interpolating measured data, as
            (re_below, re_above, input_in_range) boolean arrays.

            re_below and re_above are True where re is outside the fitted Re
            tables (the mappings clip it). input_in_range is False where input is
            outside the measured range of any Re table the result is interpolated
            from (the polynomial extrapolates), using the clipped re."""
            re = np.atleast_1d(re).astype(float)
            input = np.atleast_1d(input)
            _re = np.clip(re, res[0], res[-1])
            # the Re tables either side of each re (the same one on an exact match)
            i_hi = np.searchsorted(res, _re, side="left")
            i_lo = np.where(res[i_hi] == _re, i_hi, i_hi - 1)
            lo = np.maximum(input_min[i_lo], input_min[i_hi])
            hi = np.minimum(input_max[i_lo], input_max[i_hi])
            return re < res[0], re > res[-1], (input >= lo) & (input <= hi)

        Mappings = namedtuple("Mappings", ["grid", "oto", "in_range"])
        return Mappings(grid=grid_mapping, oto=one_to_one_mapping, in_range=in_range)

    @property
    def minre(self):
        return self.lift.re.min()

    @property
    def maxre(self):
        return self.lift.re.max()

    def clmax(self, re: npt.ArrayLike) -> npt.NDArray:
        """Maximum measured Cl, interpolated linearly in Re (clipped to the data)."""
        peak = self.lift.groupby("re").Cl.max()
        return np.interp(np.atleast_1d(re), peak.index.to_numpy(), peak.to_numpy())

    def apply(
        self,
        re: npt.NDArray,
        cl_or_alpha: npt.NDArray,
        mode: Literal["cl", "alpha"] = "cl",
        mapping: Literal["grid", "oto"] = "grid",
    ) -> xr.DataArray | pd.DataFrame:
        
        alpha_or_cl = (
            getattr(self.cl_to_alpha, mapping)(re, cl_or_alpha)
            if mode == "cl"
            else getattr(self.alpha_to_cl, mapping)(re, cl_or_alpha)
        )#.to_numpy()

        cm = (
            getattr(self.cl_to_cm, mapping)(re, cl_or_alpha)
            if mode == "cl"
            else getattr(self.alpha_to_cm, mapping)(re, cl_or_alpha)
        )#.to_numpy()

        cd = getattr(self.cl_to_cd, mapping)(
            re, cl_or_alpha if mode == "cl" else alpha_or_cl
        )#.to_numpy()
        if mapping == "oto":
            # Flag points where a fit was used outside its data: re clipped to
            # the tables (re_below_range says which side), or Cl (alpha) outside
            # the measured range at that re.
            if mode == "cl":
                checks = [
                    m.in_range(re, cl_or_alpha)
                    for m in (self.cl_to_alpha, self.cl_to_cm, self.cl_to_cd)
                ]
            else:
                checks = [
                    self.alpha_to_cl.in_range(re, cl_or_alpha),
                    self.alpha_to_cm.in_range(re, cl_or_alpha),
                    self.cl_to_cd.in_range(re, alpha_or_cl),
                ]
            re_below_range = np.logical_or.reduce([c[0] for c in checks])
            re_in_range = ~re_below_range & ~np.logical_or.reduce([c[1] for c in checks])
            in_data_range = np.logical_and.reduce([c[2] for c in checks])
            return pd.DataFrame(
                {
                    "re": re,
                    "Cl": cl_or_alpha if mode == "cl" else alpha_or_cl,
                    "alpha": alpha_or_cl if mode == "cl" else cl_or_alpha,
                    "Cm": cm,
                    "Cd": cd,
                    "re_in_range": re_in_range,
                    "re_below_range": re_below_range,
                    "in_data_range": in_data_range,
                    "valid": re_in_range & in_data_range,
                }
            )
        else:
            return xr.DataArray(
                np.stack(
                    [
                        alpha_or_cl,
                        cm,
                        cd,
                    ]
                ),
                dims=["result", "re", "cl" if mode == "cl" else "alpha"],
                coords={
                    "result": ["alpha" if mode == "cl" else "cl", "Cm", "Cd"],
                    "re": re,
                    "cl" if mode == "cl" else "alpha": cl_or_alpha,
                },
            )

    def lookup(
        self,
        re: npt.ArrayLike | Literal["sweep"],
        cl_or_alpha: npt.ArrayLike | str | Literal["sweep"],
        mode="cl",
        n_re=50,
        n_cl=50,
        clipre: bool = True,
    ) -> pd.DataFrame:
        if isinstance(re, str) and re == "sweep":
            re = np.linspace(self.pslift.re.min(), self.pslift.re.max(), n_re)

        if clipre:
            re = np.clip(re, self.minre, self.maxre)
        if isinstance(cl_or_alpha, str) and cl_or_alpha == "sweep":
            if mode == "cl":
                cl_or_alpha = np.linspace(
                    self.pslift.Cl.min(), self.pslift.Cl.max(), n_cl
                )
            else:
                cl_or_alpha = np.linspace(
                    self.pslift.alpha.min(), self.pslift.alpha.max(), n_cl
                )

        re = np.atleast_1d(np.array(re))
        cl_or_alpha = np.atleast_1d(np.array(cl_or_alpha))

        assert re.ndim == 1
        assert cl_or_alpha.ndim == 1

        result = self.apply(re, cl_or_alpha, mode)

        gb = (
            result.to_dataframe(name="value")
            .reset_index(level="result")
            .groupby("result")
        )
        return pd.concat({k: v.rename(k) for k, v in gb["value"]}, axis=1).reset_index()

    @staticmethod
    def from_files(name, lft, drg):
        with open(lft, "r") as f:
            lftp = LFTDRGParser(f)
            lft = lftp.read_all()
        with open(drg, "r") as f:
            lftp = LFTDRGParser(f)
            drg = lftp.read_all()
        return UIUCPolar(name, lft, drg)

    @staticmethod
    def download(airfoil_name: str):
        return UIUCPolar.from_files(airfoil_name, *UIUCPolar._get_uiuc_files(airfoil_name))

    @staticmethod
    def local(airfoil_name: str):
        with (
            getresource(f"uiuc/{airfoil_name}.LFT").open() as lft,
            getresource(f"uiuc/{airfoil_name}.DRG").open() as drg,
        ):
            return UIUCPolar(
                airfoil_name,
                LFTDRGParser(lft).read_all(),
                LFTDRGParser(drg).read_all(),
            )

    #        return UIUCPolars.from_files(*[f"acdesign/data/uiuc/{airfoil_name}.{ld}" for ld in ["LFT", "DRG"]])

    @staticmethod
    def _get_uiuc_files(airfoil_name):
        for vol in range(1, 5):
            uiucurl = (
                f"https://m-selig.ae.illinois.edu/pd/pub/lsat/vol{vol}/{airfoil_name}"
            )
            try:
                return [
                    urllib.request.urlretrieve(f"{uiucurl}.{ld}")[0]
                    for ld in ["LFT", "DRG"]
                ]
            except HTTPError:
                pass
            #try:
            #    dat = urllib.request.urlretrieve(f"https://m-selig.ae.illinois.edu/ads/coord/{airfoil_name}.dat")[0]
            #except HTTPError:
            #    dat = None
            
        else:
            return None

    def plot_drag_polar(self):
        import plotly.graph_objects as go

        fig = go.Figure()

        for re, df in self.drag.groupby("re"):
            fig.add_trace(
                go.Scatter(x=df["Cl"], y=df["Cd"], mode="lines", name=f"Re={re:.2e}")
            )
        return fig


def list_url_files(url, extension):
    resp = urllib.request.urlopen(url)
    soup = BeautifulSoup(resp, features="html.parser")

    files = [node.get("href") for node in soup.find_all("a")]
    return [f[:-4] for f in files if f.endswith(f".{extension}")]


def _list_uiucurl(vol):
    return list_url_files(f"https://m-selig.ae.illinois.edu/pd/pub/lsat/vol{vol}/", "DRG")

def _list_dat_files():
    return list_url_files("https://m-selig.ae.illinois.edu/ads/coord_seligFmt/", "dat")


def uiuc_airfoils():
    return list(chain(*[_list_uiucurl(i + 1) for i in range(4)]))

def _local_uiuc_files(suffix: str) -> list[str]:
    return sorted(
        f.name[: -len(suffix)] for f in getresource("uiuc").iterdir() if f.name.endswith(suffix)
    )


def local_uiuc_airfoils():
    """Airfoils with UIUC polar data in the package."""
    return _local_uiuc_files(".LFT")

def local_dat_airfoils():
    """Airfoils with coordinates in the package."""
    return _local_uiuc_files(".dat")


def available_sections():
    uiuc = local_uiuc_airfoils()
    dat = local_dat_airfoils()
    
    return set(uiuc).intersection(set(dat))

