"""How far the fast linear model (Aircraft.fast_airspeed_sweep) is from the full
AVL sweeps committed for MACE2 options 1-3 and MACE0, and how long it takes.

Run from anywhere: python examples/solar_plane/fast_sweep_check.py
The numbers are in docs/plans/fast-performance.md.
"""

import sys
import time
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import pandas as pd
from loguru import logger

HERE = Path(__file__).parent
sys.path[:0] = [str(HERE / "mace2"), str(HERE / "mace0")]
logger.remove()

import mace0  # noqa: E402
import mace2_design as md  # noqa: E402

from acdesign.atmosphere import Atmosphere  # noqa: E402


def compare(name, aircraft, atm, full: pd.DataFrame):
    u = full.u.to_numpy()
    with TemporaryDirectory() as ws:
        t = time.perf_counter()
        fast = aircraft.fast_airspeed_sweep(atm, u.min(), u.max(), 1, avl_workspace=ws)
        seconds = time.perf_counter() - t
    fast = fast.set_index("u").loc[u]
    full = full.set_index("u")
    # every speed where both have a drag figure (MACE0's are all flagged for Re
    # below the polar data, but have one)
    both = (np.isfinite(fast.cd) & np.isfinite(full.cd)).to_numpy()
    power = 100 * (fast.power / full.power - 1)[both]
    flags = ["valid", "cl_in_range", "re_below_range"]
    row = dict(
        case=name,
        speeds=f"{u.min():.0f}-{u.max():.0f}",
        seconds=seconds,
        flags_differ_at=", ".join(f"{v:.0f}" for v in u[(fast[flags] != full[flags]).any(axis=1).to_numpy()]) or "-",
        max_abs_power_pct=np.abs(power).max(),
        mean_power_pct=power.mean(),
        max_abs_cd_pct=np.abs(100 * (fast.cd / full.cd - 1)[both]).max(),
        max_abs_dalpha_deg=np.abs(fast.alpha - full.alpha).max(),
    )
    return row, fast.reset_index()


rows, missions = [], []
for option, f in md.OPTION_SWEEPS.items():
    m = md.build(md.OPTIONS[option])
    full = pd.read_csv(f)
    row, fast = compare(f"MACE2 {option}", m.aircraft, m.atm, full)
    rows.append(row)
    a, b = md.mission(m, full)["likely"], md.mission(m, fast)["likely"]
    for key, label in [
        ("max_solar_speed", "max solar speed (m/s)"),
        ("climb_power", "climb power (W)"),
    ]:
        missions.append(dict(case=option, figure=label, full=a.get(key), fast=b.get(key)))
    for u in (20, 30):
        missions.append(dict(
            case=option, figure=f"no-sun endurance at {u} m/s (min)",
            full=a["endurance_no_sun"].get(u), fast=b["endurance_no_sun"].get(u),
        ))
for name, (alt, _, _) in mace0.sweeps.items():
    full = pd.read_csv(mace0.HERE / f"airspeed_sweep_{name}.csv")
    rows.append(compare(f"MACE0 {name}", mace0.aircraft, Atmosphere.alt(alt), full)[0])

pd.set_option("display.width", 200)
print(pd.DataFrame(rows).round(3).to_string(index=False))
print()
print(pd.DataFrame(missions).assign(diff_pct=lambda d: 100 * (d.fast / d.full - 1)).round(2).to_string(index=False))
