"""Fit a performance model to a SITL calibration flight (sitl_calibration_flight.py).

The SITL "plane" model is 2 kg with a 0.45 m^2 wing and a 0.24 m chord
(libraries/SITL/SIM_Plane.h). Its battery current is 50 A x throttle^2 with
thrust in proportion to throttle, not a propulsion model, so the propulsion is
fitted as a polynomial in thrust (PolynomialPropulsion) rather than with
momentum theory. The model is saved as sitl_plane_model.json next to this
script (a SITL output, committed) for sitl_mission.py.
The glide drag is checked two ways: from the energy balance (what the fit uses)
and from the IMU accelerations with the logged angle of attack.

    python examples/sitl/sitl_fit.py [log.bin]
"""

import sys
from pathlib import Path

import numpy as np
import pandas as pd

from acdesign.flightlog import FlightLog, LogSetup, airspeed_calibration, flight_state, steady_windows
from acdesign.performance.fit import binned, compare, glide_points, model_from_flight
from acdesign.performance.model import PerformanceModel

HERE = Path(__file__).parent
MASS, S, CHORD, CL_MAX = 2.0, 0.45, 0.24, 1.0  # CL_MAX: not measured, a placeholder
N_PROPS, DIAMETER = 1, 0.25  # SITL has no prop; any disk gives the same fit quality


def main():
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else sorted((HERE / "logs").glob("*.bin"))[-1]
    log = FlightLog.read(path)
    state = flight_state(log, LogSetup())
    straight = ((state.tas > 8) & (state.roll.abs() < np.radians(20))).to_numpy()
    cal = airspeed_calibration(state, straight, log=path.name)
    print(f"{path.name}: airspeed scale {cal.scale:.3f} (rms {cal.rms:.2f} m/s), density {state.rho.median():.3f}")
    if cal.warnings:  # SITL's airspeed is exact: the scale is checked, not applied
        print("airspeed calibration: " + "; ".join(cal.warnings))
    glides, powered = steady_windows(state, "glide"), steady_windows(state, "powered")
    print(f"{len(glides)} glide and {len(powered)} powered windows")

    # glide drag from the IMU, window by window
    pts = glide_points(glides, MASS, S, CHORD)
    imu = []
    for _, w in glides.iterrows():
        d = state[(state.t >= w.t0) & (state.t <= w.t1)]
        q = 0.5 * d.rho * d.tas**2 * S
        imu.append((-MASS * (d.accx * np.cos(d.aoa) + d.accz * np.sin(d.aoa)) / q).mean())
    print(f"glide CD, energy balance {pts.cd.mean():.4f}, IMU {np.mean(imu):.4f}; CL {pts.cl.mean():.3f}")

    model = model_from_flight(
        glides, powered, "SITL plane", MASS, S, CHORD, CL_MAX, N_PROPS, DIAMETER, source=f"fitted to {path.name}",
        airspeed_calibration=[cal],
        propulsion_kind="polynomial",
        max_power=float(state.power_prop.max()),
    )
    pol = model.polars["likely"]
    print(f"polar CD0 {pol.cd0:.4f}, k {pol.k:.4f}; CL {pol.cl_range[0]:.2f}-{pol.cl_range[1]:.2f}")
    pd.set_option("display.width", 200)
    for w in (glides, powered):
        print(binned(compare(model, w)).round(3).to_string(index=False))
    prop = model.propulsion["likely"]
    print(f"propulsion: power = {prop.idle_power:.1f} + {prop.c1:.3f} T + {prop.c2:.4f} T^2 W "
          f"(SIM_Plane: 12.6 V x 50 A x (T / 28 N)^2 = {12.6 * 50 / 28**2:.4f} T^2 at full charge)")  # fmt: skip
    out = model.save(HERE / "sitl_plane_model.json")
    print(f"model: {out}")
    return PerformanceModel.load(out)


if __name__ == "__main__":
    main()
