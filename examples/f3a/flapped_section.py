"""XFOIL polars of the F3A section with a deflected plain flap: flapped_section.csv.

NACA 0010 (the wings have no section chosen yet), flap 30%, 40% and 50% of chord, at the
two Reynolds numbers that bracket the model. ch is XFOIL's hinge moment per
q c^2 per unit span, positive when the air pushes the flap back up. Points that do
not converge are left out. Needs xfoil on the path; only run it to remake the csv.

Some Linux packages of XFOIL stop on harmless floating point exceptions. A shared
library that defines an empty _gfortran_set_fpe, in LD_PRELOAD, gets past that.
"""

import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path

import pandas as pd

FLAP_CHORDS = (0.3, 0.4, 0.5)
DEFLECTIONS = (0.01, 5, 10, 15, 20, 25, 30, 40)
REYNOLDS = (200_000, 400_000)


def run(case):
    cf, delta, re = case
    rows = []
    for sweep in ("ASEQ 0 -12 0.25", "ASEQ 0 6 0.5", "ASEQ -1 -8 1"):
        with tempfile.TemporaryDirectory() as folder:
            commands = [
                "PLOP", "G F", "", "NACA 0010",
                "GDES", "FLAP", f"{1 - cf}", "999", "0.5", f"{delta}", "EXEC", "",
                "PPAR", "N 180", "", "",
                "OPER", f"VISC {re}", "HINC", "ITER 60",
                "PACC", "polar.txt", "", sweep, "PACC", "", "QUIT", "",
            ]  # fmt: skip
            subprocess.run(
                ["xfoil"], input="\n".join(commands), text=True,
                capture_output=True, cwd=folder, timeout=120,
            )  # fmt: skip
            polar = Path(folder, "polar.txt")
            for line in polar.read_text().splitlines() if polar.exists() else []:
                try:
                    alpha, cl, cd, _, cm, ch, *_ = [float(v) for v in line.split()]
                except ValueError:
                    continue  # header lines
                rows.append((cf, round(delta), re, alpha, cl, cd, cm, ch))
    return rows


if __name__ == "__main__":
    with ThreadPoolExecutor(4) as pool:
        rows = sum(pool.map(run, product(FLAP_CHORDS, DEFLECTIONS, REYNOLDS)), [])
    keys = ["cf", "re", "delta", "alpha"]
    polars = pd.DataFrame(rows, columns=["cf", "delta", "re", "alpha", "cl", "cd", "cm", "ch"])
    polars = polars.drop_duplicates(keys).sort_values(keys)
    polars.to_csv(Path(__file__).parent / "flapped_section.csv", index=False)
