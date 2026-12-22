import urllib.request
from collections import namedtuple
from importlib.resources import files
from io import StringIO, TextIOWrapper
from itertools import chain
from typing import Literal
from urllib.error import HTTPError, URLError

import numpy as np
import numpy.typing as npt
import pandas as pd
import xarray as xr
from bs4 import BeautifulSoup
from loguru import logger
from scipy.interpolate import PchipInterpolator

all_resources = files("acdesign.data")


def getresource(name: str):
    return all_resources / name


def _re_brackets(res: npt.NDArray, re: npt.NDArray) -> tuple[npt.NDArray, npt.NDArray, npt.NDArray]:
    """For each re, clipped to the sorted table Re values res: the indices of the
    tables either side (the same one on an exact match) and the weight on the
    upper one, linear in log(Re)."""
    _re = np.clip(re, res[0], res[-1])
    i_hi = np.searchsorted(res, _re, side="left")
    i_lo = np.where(res[i_hi] == _re, i_hi, i_hi - 1)
    span = np.log(res[i_hi]) - np.log(res[i_lo])
    w = np.divide(np.log(_re) - np.log(res[i_lo]), span, out=np.zeros_like(span), where=span > 0)
    return i_lo, i_hi, w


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

        cl = df.Cl.to_numpy()
        return df.assign(
            pre_stall=LFTDRGParser.pre_stall(cl), to_clmax=LFTDRGParser.to_clmax(cl)
        )

    @staticmethod
    def to_clmax(cl: npt.NDArray) -> npt.NDArray:
        """The pre-stall points up to and including the peak Cl: the part of one
        table (ordered by increasing alpha) where alpha, Cm and Cd are functions
        of Cl. It leaves out the first falling point that pre_stall keeps."""
        mask = LFTDRGParser.pre_stall(cl)
        if mask.any():
            mask &= np.arange(len(cl)) <= np.flatnonzero(mask)[np.argmax(cl[mask])]
        return mask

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
        # Cl-keyed mappings stop at the peak Cl, where Cl stops being monotonic
        lift_to_clmax = self.lift.loc[self.lift.to_clmax]
        drag_to_clmax = self.drag.loc[self.drag.to_clmax]

        self.cl_to_cd = UIUCPolar.create_mapping(drag_to_clmax, "Cl", "Cd")
        self.alpha_to_cl = UIUCPolar.create_mapping(self.pslift, "alpha", "Cl")
        self.cl_to_cm = UIUCPolar.create_mapping(lift_to_clmax, "Cl", "Cm")
        self.alpha_to_cm = UIUCPolar.create_mapping(self.pslift, "alpha", "Cm")
        self.cl_to_alpha = UIUCPolar.create_mapping(lift_to_clmax, "Cl", "alpha")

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

    def linear_approximation(
        self, re: npt.ArrayLike, cl_range: tuple[float, float] = (-0.3, 0.5)
    ) -> tuple[npt.NDArray, npt.NDArray]:
        """Zero-lift alpha (degrees) and lift slope (per degree) at each re.

        Each lift table gets a least-squares line through its pre-stall points
        with Cl in cl_range; the results are interpolated linearly in log(Re)
        between tables, with re clipped to them. The default range is the
        attached, roughly linear part of the SG6041 and SD8020 data, about seven
        points per table: a narrower one follows the scatter of a few points.
        Raises if a table the result needs does not reach both ends of
        cl_range.
        """
        lo, hi = cl_range
        res, lines = [], []
        for table_re, grp in self.pslift.groupby("re"):
            pts = grp.loc[(grp.Cl >= lo) & (grp.Cl <= hi)]
            covered = len(pts) >= 2 and grp.Cl.min() <= lo and grp.Cl.max() >= hi
            slope, intercept = np.polyfit(pts.alpha, pts.Cl, 1) if covered else (np.nan, np.nan)
            res.append(table_re)
            lines.append((-intercept / slope, slope))
        res, lines = np.array(res), np.array(lines)
        re = np.atleast_1d(re).astype(float)
        i_lo, i_hi, w = _re_brackets(res, re)
        out = np.where(
            (w > 0)[:, None], (1 - w[:, None]) * lines[i_lo] + w[:, None] * lines[i_hi], lines[i_lo]
        )
        if np.isnan(out).any():
            bad = np.isnan(out).any(axis=1)
            raise ValueError(
                f"{self.name}: the lift data do not cover Cl {lo} to {hi} at Re "
                f"{np.unique(np.concatenate([res[i_lo[bad]], res[i_hi[bad]]])).round()}"
            )
        return out[:, 0], out[:, 1]

    @staticmethod
    def create_mapping(df: pd.DataFrame, source_col: str, target_col: str):
        """Mappings from source_col to target_col built from the measured tables.

        Each Re table is interpolated with a PCHIP curve through its points
        (repeated source values averaged), which follows the data and does not
        overshoot between points. Between tables the result is interpolated
        linearly in log(Re). Re outside the tables is clipped to them (in_range
        says so); a source value outside the measured range of a table the
        result needs gives NaN.
        """
        curves = {}
        for re, grp in df.groupby("re"):
            table = grp.groupby(source_col)[target_col].mean()
            if len(table) >= 2:
                curves[re] = PchipInterpolator(
                    table.index.to_numpy(), table.to_numpy(), extrapolate=False
                )
        if not curves:
            raise ValueError(f"No Re table has two {source_col} points to interpolate")
        res = np.array(sorted(curves))
        # measured range of the input at each Re table
        input_min = np.array([curves[re].x[0] for re in res])
        input_max = np.array([curves[re].x[-1] for re in res])

        def one_to_one_mapping(re: npt.ArrayLike, input: npt.ArrayLike) -> npt.NDArray:
            """target at each (re, input) pair."""
            re = np.atleast_1d(re).astype(float)
            input = np.atleast_1d(input).astype(float)
            assert np.ndim(re) == 1, "re must be 1d array or scalar"
            assert np.ndim(input) == 1, "input must be 1d array or scalar"
            assert len(re) == len(input), "re and input must be same length"

            i_lo, i_hi, w = _re_brackets(res, re)
            v_lo, v_hi = np.full(len(re), np.nan), np.full(len(re), np.nan)
            for i, r in enumerate(res):
                for v, idx in ((v_lo, i_lo), (v_hi, i_hi)):
                    if (sel := idx == i).any():
                        v[sel] = curves[r](input[sel])
            # on an exact match (w 0) only that table counts
            return np.where(w > 0, (1 - w) * v_lo + w * v_hi, v_lo)

        def grid_mapping(
            re, input, coords: dict[str, npt.ArrayLike] | None = None
        ) -> xr.DataArray:
            """target on the grid of re x input, as a DataArray with dims
            (re, source_col)."""
            coords = coords if coords else {source_col: input, "re": re}
            coords = {k: np.atleast_1d(v) for k, v in coords.items()}
            re = np.atleast_1d(re).astype(float)
            parm = np.atleast_1d(input).astype(float)
            if re.ndim != 1 or parm.ndim != 1:
                raise ValueError("grid mapping needs 1d re and input")
            _parm, _re = np.meshgrid(parm, re, indexing="ij")
            results = one_to_one_mapping(_re.ravel(), _parm.ravel()).reshape(_parm.shape)
            return xr.DataArray(results, dims=list(coords.keys()), coords=coords).T

        def in_range(
            re: npt.ArrayLike, input: npt.ArrayLike
        ) -> tuple[npt.NDArray, npt.NDArray, npt.NDArray]:
            """Where the mappings above are interpolating measured data, as
            (re_below, re_above, input_in_range) boolean arrays.

            re_below and re_above are True where re is outside the Re tables (the
            mappings clip it). input_in_range is False where input is outside the
            measured range of any Re table the result is interpolated from (the
            mappings return NaN there), using the clipped re."""
            re = np.atleast_1d(re).astype(float)
            input = np.atleast_1d(input)
            i_lo, i_hi, _ = _re_brackets(res, re)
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
        """Maximum measured Cl, interpolated linearly in log(Re) (clipped to the
        data)."""
        peak = self.lift.groupby("re").Cl.max()
        return np.interp(
            np.log(np.atleast_1d(re).astype(float)), np.log(peak.index.to_numpy()), peak.to_numpy()
        )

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
    def download(airfoil_name: str, timeout: float = 30):
        """Download the LFT and DRG tables from the UIUC database.

        Raises:
            FileNotFoundError: no volume has the airfoil, or the site can't be reached.
        """
        lft, drg = UIUCPolar._get_uiuc_files(airfoil_name, timeout)
        return UIUCPolar(
            airfoil_name,
            LFTDRGParser(StringIO(lft)).read_all(),
            LFTDRGParser(StringIO(drg)).read_all(),
        )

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
    def _get_uiuc_files(airfoil_name: str, timeout: float = 30) -> list[str]:
        """The text of the airfoil's LFT and DRG files, from the first volume with both."""
        for vol in range(1, 5):
            base = f"https://m-selig.ae.illinois.edu/pd/pub/lsat/vol{vol}/{airfoil_name}"
            texts = []
            try:
                for suffix in ("LFT", "DRG"):
                    with urllib.request.urlopen(f"{base}.{suffix}", timeout=timeout) as response:
                        texts.append(response.read().decode(errors="replace"))
            except HTTPError as ex:
                if ex.code == 404:
                    continue
                raise FileNotFoundError(f"Cannot download {airfoil_name} from {base}") from ex
            except (URLError, TimeoutError) as ex:
                raise FileNotFoundError(f"Cannot download {airfoil_name} from {base}") from ex
            return texts
        raise FileNotFoundError(f"No UIUC volume has polars for {airfoil_name}")

    def plot_drag_polar(self):
        import plotly.graph_objects as go

        fig = go.Figure()

        for re, df in self.drag.groupby("re"):
            fig.add_trace(
                go.Scatter(x=df["Cl"], y=df["Cd"], mode="lines", name=f"Re={re:.2e}")
            )
        return fig


def list_url_files(url, extension):
    resp = urllib.request.urlopen(url, timeout=30)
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

