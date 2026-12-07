"""Sensitivity of MACE2 option 1 drag/power to pipeline issues found in review.

Run from the repo root with the acdesign conda env:
    python docs/review_scripts/sensitivity.py <output_dir>
AVL runs go to <output_dir>; nothing in the repo is written.
"""
import importlib.util
import shutil
import sys
from pathlib import Path

import numpy as np
import pandas as pd
from loguru import logger

logger.remove()

SCRATCH = Path(sys.argv[1])
spec = importlib.util.spec_from_file_location(
    "opt1", "examples/solar_plane/mace2/mace2_option1.py"
)
opt1 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(opt1)
aircraft = opt1.aircraft

import acdesign.aircraft.wing_panel as wp
from acdesign.atmosphere import Atmosphere
from acdesign.airfoils.polar import UIUCPolar

atm = Atmosphere.alt(6000)
speeds = [11, 13, 15, 20, 25]

orig_lin = UIUCPolar.linear_approximation


def run(tag, with_dat, alpha0_inc=True, true_mu=False):
    ws = SCRATCH / tag
    shutil.rmtree(ws, ignore_errors=True)
    ws.mkdir(parents=True)
    # dump_selig writes to the module-level AVL_WORKSPACE; point it at ws or a dump dir
    wp.AVL_WORKSPACE = str(ws if with_dat else SCRATCH / "_discard")
    (SCRATCH / "_discard").mkdir(exist_ok=True)
    if not alpha0_inc:
        UIUCPolar.linear_approximation = lambda self, re, cl1=0.5: (
            np.zeros(1), orig_lin(self, re, cl1)[1]
        )
    else:
        UIUCPolar.linear_approximation = orig_lin
    a = Atmosphere.alt(6000)
    if true_mu:
        a.mu = a.v * 1e-5 * a.rho
    rows = []
    for u in speeds:
        r = aircraft.calculate_design_point(a, u, 1.0, f"u_{u:02d}", str(ws))
        tf = (ws / f"total_forces_u_{u:02d}.out").read_text()
        elev = float(tf.split("elevator")[1].split("=")[1].split()[0])
        cdff = float(tf.split("CDff  =")[1].split()[0])
        rows.append(dict(case=tag, u=u, alpha=float(np.squeeze(r["alpha"])),
                         elev=elev, CDff=cdff, wing_cd=r["wing_cd"],
                         cd=r["cd"], power=float(np.squeeze(r["power"]))))
    UIUCPolar.linear_approximation = orig_lin
    return pd.DataFrame(rows)


out = pd.concat([
    run("as_is_no_dat", with_dat=False),
    run("dat_plus_alpha0", with_dat=True),
    run("dat_only", with_dat=True, alpha0_inc=False),
    run("dat_only_true_mu", with_dat=True, alpha0_inc=False, true_mu=True),
])
pd.set_option("display.width", 200)
print(out.round(4).to_string(index=False))
out.to_csv(SCRATCH / "sensitivity.csv", index=False)
