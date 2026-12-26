"""Airspeed and load factor in logged F3A flights, for docs/f3a_zero_alpha.md.

Needs numpy, pandas and scipy, and a checkout of pyflightcoach/flightdata:

    python docs/review_scripts/f3a_flight_loads.py ~/projects/flightdata

Load factor is the acceleration across the flight path plus gravity, from the
velocities in the Flight Coach files. Those files hold no wind, so speeds are ground
speeds. cl is what the 5 kg, 0.975 m^2 box biplane needs for the same load and speed.
"""

import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.ndimage import uniform_filter1d

FLIGHTS = ["F3A_F23_22_04_28_00000231", "F3A_P23_22_05_31_00000350", "F3A_P23_23_08_11_00000094"]

rows = []
for name in FLIGHTS:
    file = Path(sys.argv[1]).expanduser() / f"examples/data/manual_{name}.json"
    data = pd.DataFrame(json.loads(file.read_text())["data"]).astype(float)
    t = data.time.to_numpy() / 1e6
    vel = data[["VN", "VE", "VD"]].to_numpy()
    speed = np.linalg.norm(vel, axis=1)
    window = int(0.25 / np.median(np.diff(t)))
    force = np.gradient(uniform_filter1d(vel, window, axis=0), t, axis=0) / 9.81 - [0, 0, 1]
    path = vel / np.maximum(speed, 1)[:, None]
    n = np.linalg.norm(force - (force * path).sum(axis=1)[:, None] * path, axis=1)
    cl = n * 5 * 9.81 / (0.5 * 1.225 * np.maximum(speed, 1) ** 2 * 0.975)
    height = data.D.max() - data.D
    flying = (height > height.max() / 4) & (speed > 8)
    down = flying & (vel[:, 2] > 0.9 * speed)
    up = flying & (vel[:, 2] < -0.9 * speed)
    row = dict(flight=name, V_median=np.median(speed[flying]), V_down=np.median(speed[down]), V_up=np.median(speed[up]))
    for p in (50, 95, 99):
        row |= {f"n_{p}": np.percentile(n[flying], p), f"cl_{p}": np.percentile(cl[flying], p)}
    rows.append(row)
print(pd.DataFrame(rows).round(2).to_string(index=False))
