"""BUDDI endurance and range over an airspeed sweep at sea level.

Ported from the old AircraftAero / Performance model to the AVL based Aircraft.
Mission assumptions follow the old model: 12S 22.5 Ah LiPo, 0.5 A avionics draw,
range measured into a headwind.

Run from anywhere: python examples/buddi/buddi_performance.py
"""

from pathlib import Path

import pandas as pd

from acdesign.atmosphere import Atmosphere
from acdesign.performance.propulsion import Battery

from buddi import buddi

wind = 0.0  # headwind, m/s
battery = Battery.lipo(12, 22.5)
avionics_power = 0.5 * battery.v0  # 0.5 A for avionics and servos

workspace = Path(__file__).parent / "avl_workspace"
workspace.mkdir(exist_ok=True)

results = buddi.airspeed_sweep(Atmosphere.alt(0), 12, 30, 1, 1.0, workspace)

results = results.assign(preq=results.power + avionics_power)
results = results.assign(endurance=battery.endurance(results.preq))  # s
results = results.assign(range=(results.u - wind) * results.endurance)  # m


if __name__ == "__main__":
    pd.set_option("display.width", 200)
    print(
        results.assign(endurance_min=results.endurance / 60, range_km=results.range / 1000)
        .loc[:, ["u", "alpha", "cl", "cd", "power", "preq", "endurance_min", "range_km"]]
        .round(3)
        .to_string(index=False)
    )
    best_e = results.loc[results.endurance.idxmax()]
    best_r = results.loc[results.range.idxmax()]
    print(f"Max endurance {best_e.endurance / 60:.0f} min at {best_e.u:.0f} m/s")
    print(f"Max range {best_r.range / 1000:.0f} km at {best_r.u:.0f} m/s")
