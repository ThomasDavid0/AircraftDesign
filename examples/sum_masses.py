"""Total mass, CG and inertia of the components listed in massprops.csv.

Units are those of the CSV (mass in g, positions in mm).
Run from anywhere: python examples/sum_masses.py
"""

from pathlib import Path

import geometry as g
import pandas as pd

df = pd.read_csv(Path(__file__).parent / "massprops.csv", skipinitialspace=True)

total_mass = df.mass.sum()
cg = g.Point(*(df[["x", "y", "z"]].multiply(df.mass, axis=0).sum() / total_mass))

# Each component as a point mass, moved from its own position to the combined CG.
total = sum(
    g.Mass.point(row.mass).offset(g.Point(row.x, row.y, row.z) - cg)
    for row in df.itertuples()
)

if __name__ == "__main__":
    print(f"Total mass: {total_mass:.1f}")
    print(f"CG: x={cg.x[0]:.1f}, y={cg.y[0]:.1f}, z={cg.z[0]:.1f}")
    print(f"Inertia about CG:\n{total}")
