import re
from pathlib import Path
from typing import NamedTuple, TextIO

import numpy as np
import pandas as pd
from scipy.interpolate import make_interp_spline


def get_safe_name(key: str, keys: list[str]) -> str:
    """Get a safe name for a key that is not already in keys."""
    if key not in keys:
        return key
    i = 1
    while f"{key}_{i}" in keys:
        i += 1
    return f"{key}_{i}"




def _parse_avl_dict(f: TextIO, start: str | None, stop="-" * 50):
    data = {}
    start_seen = False or start is None
    for line in f:
        if not start_seen:
            if line.startswith(start):
                start_seen = True
        elif stop in line:
            break
        elif "=" in line:
            # AVL leaves no space before a minus sign that fills the field ("=-0.0000578")
            entries = line.replace("=", " = ").split()
            if len(entries) < 3:
                continue
            for key, operator, value in zip(
                entries[:-2], entries[1:-1], entries[2:]
            ):
                if operator == "=":
                    try:
                        if key in data:
                            key = get_safe_name(key, list(data.keys()))
                        data[key] = float(value)
                    except ValueError:
                        data[key] = value
    return data

def parse_avl_dict(file: str | Path | TextIO, start: str | None, stop="-" * 50) -> dict:
    if not hasattr(file, "read"):
        with Path(file).open("r") as f:
            return _parse_avl_dict(f, start, stop)
    return _parse_avl_dict(file, start, stop)

def parse_total_forces(file: Path) -> dict:
    """Parse AVL total forces output file into a named tuple."""
    return parse_avl_dict(file, " Vortex Lattice Output -- Total Forces")


def parse_stability_derivatives(file: Path) -> NamedTuple:
    return parse_avl_dict(
        file,
        " Stability-axis derivatives...",
    )


def parse_strip_force_df(file: Path) -> pd.DataFrame:
    """Read an AVL strip forces file into one dataframe.

    surface_id numbers the surfaces in file order (names need not be unique).
    """
    dfs = []
    current_surface = None



    with Path(file).open("r") as f:
        while True:
            while current_surface is None:
                l = f.readline()
                if l == "":
                    return pd.concat(dfs, ignore_index=True)
                if l.startswith("  Surface #"):
                    current_surface = l[17:].strip()
                    
            kwargs = parse_avl_dict(
                f, None, " Strip Forces referred to Strip Area, Chord"
            )

            # older AVL, such as avl/avl.exe, writes "c cl" for c_cl and no Xle or Zle
            columns = re.sub(r"\bc cl\b", "c_cl", f.readline()).split()
            rows = []
            while True:
                row = f.readline().strip().split()
                if len(row) == len(columns) - 1 and row[0].isdigit() and columns[-1] == "C.P.x/c":
                    row.append("nan")  # older AVL leaves it blank near zero lift
                if len(row) == len(columns):
                    rows.append([float(v) for v in row])
                else:
                    break
            expected = kwargs.get("Spanwise")
            if expected is not None and len(rows) != int(expected):
                raise ValueError(f"{Path(file).name}, {current_surface}: {len(rows)} strips read of {int(expected)}; "
                                 f"columns {columns}, stopped at {row}")  # fmt: skip
            wing, panel = None, None
            if "panel" in current_surface:
                wing, panel = current_surface.split(" ")[0].split("_panel_", 1)
                panel = int(panel)
            
            dfs.append(
                pd.DataFrame(rows, columns=columns).assign(
                    surface_id=len(dfs), surface=current_surface, wing=wing, panel=panel, **kwargs
                )
            )
            current_surface = None


def parse_strip_positions(file: Path) -> pd.DataFrame:
    """Xle, Yle, Zle of each strip, in order, from an AVL element forces file (fe)."""
    found = re.findall(r"\b([XYZ]le)\s*=\s*(\S+)", Path(file).read_text())
    return pd.DataFrame({k: [float(v) for name, v in found if name == k] for k in ("Xle", "Yle", "Zle")})


def with_strip_positions(strips: pd.DataFrame, element_file: Path) -> pd.DataFrame:
    """parse_strip_force_df's strips with Xle and Zle, taken from the element
    forces of the same geometry if the strip file has none (older AVL)."""
    if "Xle" in strips:
        return strips
    p = parse_strip_positions(element_file)
    if len(p) != len(strips) or np.abs(p.Yle.to_numpy() - strips.Yle.to_numpy()).max() > 2e-4:
        raise ValueError(f"{element_file} is not of the same strips as the strip forces")
    return strips.assign(Xle=p.Xle.to_numpy(), Zle=p.Zle.to_numpy())


def parse_strip_forces(file: Path, b: float):
    """Spline of c*cl against 2y/b for a single wing, from an AVL strip forces file.

    Uses the strips on the right half only (the YDUPLICATE images are mirrors).
    Only meaningful when the file describes one wing.
    """
    df = parse_strip_force_df(file)
    df = df.loc[~df.surface.str.contains("(YDUP)", regex=False)].sort_values("Yle")
    return make_interp_spline(df.Yle * 2 / b, df.c_cl, k=3)
