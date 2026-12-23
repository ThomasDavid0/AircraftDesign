"""A SITL mission predicted against its SITL log.

The mission (sitl_mission.waypoints, written by this script) is flown at the
4000 m site of sitl_calibration_flight.py in a steady wind: a climb, legs at
18 and 24 m/s with a climb on the second, three loiter turns, a timed loiter
descending at 16 m/s, a last leg and RTL. Airspeeds are SITL's (equivalent)
airspeed commands.

    python examples/sitl/sitl_mission.py fly   # fly it in ArduPlane SITL, keep the log in logs/
    python examples/sitl/sitl_mission.py       # predict it and compare with the newest log

The prediction flies the same .waypoints file in acdesign's simulator with the
SITL plane's model fitted to the calibration flight (sitl_plane_model.json,
from sitl_fit.py), SITL's parameters from the log, its wind and its battery
(12.6 V, 0.0145 ohm, no capacity limit: SIM_BATT_CAP_AH 0). It is compared
item by item over the mission flown in AUTO, and the feasibility report is
printed. The comparison is saved as sitl_mission_comparison.csv (a SITL output,
committed).
"""

import argparse
import shutil
import subprocess
import tempfile
import time
from pathlib import Path

import geometry as g
import numpy as np
import pandas as pd

from acdesign.flightlog import FlightLog, LogSetup, flight_state
from acdesign.mission.battery import Battery
from acdesign.mission.environment import MissionEnvironment, Site, WindProfile
from acdesign.mission.feasibility import feasibility
from acdesign.mission.replay import airborne, compare_by_item
from acdesign.mission.simulator import SimSettings, Simulator
from acdesign.mission.waypoints import (
    DO_CHANGE_SPEED, LOITER_TIME, LOITER_TURNS, RTL, TAKEOFF, WAYPOINT, Mission, MissionItem, read_waypoints,
)  # fmt: skip
from acdesign.performance.model import PerformanceModel

HERE = Path(__file__).parent
WAYPOINTS = HERE / "sitl_mission.waypoints"
MODEL = HERE / "sitl_plane_model.json"
OUT = HERE / "sitl_mission_comparison.csv"
WIND = (5.0, 270.0)  # m/s from degrees: SIM_WIND_SPD, SIM_WIND_DIR
REL = 3  # MAV_FRAME_GLOBAL_RELATIVE_ALT


def mission() -> Mission:
    from sitl_calibration_flight import HOME, offset

    def item(seq, cmd, p=(0, 0, 0, 0), dn=None, de=None, alt=0.0):
        lat, lon = offset(dn, de) if dn is not None else (0, 0)
        return MissionItem(seq, cmd, REL, tuple(float(v) for v in p), lat / 1e7, lon / 1e7, alt)

    items = [
        MissionItem(0, WAYPOINT, 0, (0, 0, 0, 0), HOME[0], HOME[1], HOME[2]),
        item(1, TAKEOFF, (15, 0, 0, 0), 0, 0, 300),
        item(2, DO_CHANGE_SPEED, (0, 18, -1, 0)),
        item(3, WAYPOINT, dn=2000, de=0, alt=300),
        item(4, WAYPOINT, dn=2000, de=2000, alt=300),
        item(5, DO_CHANGE_SPEED, (0, 24, -1, 0)),
        item(6, WAYPOINT, dn=0, de=2000, alt=400),
        item(7, LOITER_TURNS, (3, 0, 150, 0), 0, 2000, 400),
        item(8, DO_CHANGE_SPEED, (0, 16, -1, 0)),
        item(9, LOITER_TIME, (180, 0, -120, 0), -1000, 1000, 300),
        item(10, WAYPOINT, dn=-1500, de=0, alt=300),
        item(11, RTL),
    ]
    return Mission(g.GPS(*HOME[:3]), items, "sitl_mission")


def fly(speedup: float, out_dir: Path) -> Path:
    from pymavlink import mavutil
    from sitl_calibration_flight import ARDUPILOT, HOME, arm, set_param, upload

    m_ = read_waypoints(WAYPOINTS)
    items = [(it.command, it.frame if it.seq else 0, *it.params, int(it.lat * 1e7), int(it.lon * 1e7), it.alt)
             for it in m_.items]  # fmt: skip
    binary = ARDUPILOT / "build" / "sitl" / "bin" / "arduplane"
    defaults = ARDUPILOT / "Tools" / "autotest" / "models" / "plane.parm"
    run = Path(tempfile.mkdtemp(prefix="sitl_"))
    sitl = subprocess.Popen(
        [str(binary), "--model", "plane", "--speedup", str(speedup), "--wipe", "--defaults", str(defaults),
         "--home", ",".join(map(str, HOME)), "-I0"],
        cwd=run, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )  # fmt: skip
    rtl_seq = max(it.seq for it in m_.items)
    try:
        time.sleep(2)
        m = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)
        m.wait_heartbeat(timeout=30)
        set_param(m, "LOG_DISARMED", 0)
        set_param(m, "SIM_WIND_SPD", WIND[0])
        set_param(m, "SIM_WIND_DIR", WIND[1])
        upload(m, items)
        print(f"mission uploaded, SITL in {run}")
        armed, t_rtl, seq = False, None, 0
        while True:
            msg = m.recv_match(type=["GLOBAL_POSITION_INT", "MISSION_CURRENT"], blocking=True, timeout=10)
            if msg is None:
                raise TimeoutError("no messages from SITL")
            if msg.get_type() == "MISSION_CURRENT":
                seq = msg.seq
                continue
            t = msg.time_boot_ms / 1000
            if not armed:
                if t > 30:
                    m.set_mode("AUTO")
                    arm(m)
                    hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=5)
                    armed = bool(hb and hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                continue
            if seq == rtl_seq and t_rtl is None:
                t_rtl = t
                print(f"RTL at {t:.0f} s")
            if t_rtl is not None and t - t_rtl > 120:
                break
            if t > 3 * 3600:
                raise TimeoutError("mission did not reach RTL")
        arm(m, force_disarm=True)
        time.sleep(5)
    finally:
        sitl.terminate()
        sitl.wait(10)
    logs = sorted((run / "logs").glob("*.BIN"), key=lambda p: p.stat().st_mtime)
    out_dir.mkdir(exist_ok=True)
    dest = out_dir / f"sitl_mission_{time.strftime('%Y%m%d_%H%M%S')}.bin"
    shutil.copy(logs[-1], dest)
    shutil.rmtree(run)
    print(f"log: {dest} ({dest.stat().st_size / 1e6:.0f} MB)")
    return dest


def sitl_battery(params: dict) -> Battery:
    """SITL's battery: SIM_BATT_VOLTAGE with SIM_Plane's 0.0145 ohm, no capacity
    limit (SIM_BATT_CAP_AH 0): a flat curve and a large capacity."""
    v = params.get("SIM_BATT_VOLTAGE", 12.6)
    cap = params.get("SIM_BATT_CAP_AH", 0) or 1000.0
    return Battery(1, cap, 0.0145, ocv=(np.array([0.0, 1.0]), np.array([v, v])), reserve=0.0, name="SITL")


def predict(log_path: Path):
    pd.set_option("display.width", 250)
    model = PerformanceModel.load(MODEL)
    log = FlightLog.read(log_path)
    state = flight_state(log, LogSetup())
    p = log.params
    m = read_waypoints(WAYPOINTS)
    home = m.home
    site = Site(float(home.lat[0]), float(home.long[0]), float(home.alt[0]), "UTC", "sitl")
    wind = WindProfile.uniform(p.get("SIM_WIND_SPD", 0.0), p.get("SIM_WIND_DIR", 0.0))
    env = MissionEnvironment(site, pd.Timestamp("2027-01-01 12:00", tz="UTC"), 4 * 3600, wind=wind, solar=False)
    settings = SimSettings.from_params(p, dt=0.5)
    legs = m.legs(settings.loiter_radius, settings.rtl_altitude)
    sim = Simulator(model, sitl_battery(p), env, settings)
    fly_ = state[airborne(state)]
    run = sim.run(legs, heading0=float(fly_.yaw.iloc[0]))
    print(f"{log_path.name}: simulated {run.summary['duration'] / 60:.1f} min ({run.reason}); model {model.name}")

    c = compare_by_item(run.data, state)
    c = c[c["item"] < max(it.seq for it in m.items)]  # RTL: the log loiters at home, the simulation lands
    c.to_csv(OUT, index=False, float_format="%.4g")
    print(c.round(2).to_string(index=False))
    tot = c[["log_duration", "sim_duration", "log_load", "sim_load"]].sum()
    # the first leg starts where the climb-out ended: SITL rolls along the runway and climbs out east
    later = c[c["item"] > c["item"].min()][["log_duration", "sim_duration", "log_load", "sim_load"]].sum()
    for label, t in (("all items flown in AUTO", tot), ("from the second leg", later)):
        print(f"{label}: time {t.log_duration / 60:.1f} min SITL, {t.sim_duration / 60:.1f} predicted; energy "
              f"{t.log_load:.1f} Wh SITL, {t.sim_load:.1f} predicted (SITL / predicted {t.log_load / t.sim_load:.3f})")  # fmt: skip

    rep = feasibility(sim, legs, heading0=float(fly_.yaw.iloc[0]))
    print("\nFeasibility (SITL battery: no capacity limit, so no reserve)")
    print(rep.to_markdown())
    print(rep.legs[["end", "leg", "kind", "item", "duration_s", "energy_battery_wh", "climb_achieved", "min_stall_margin",
                    "min_ground_speed", "problems"]].round(2).to_string(index=False))  # fmt: skip
    return c, run


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("action", nargs="?", default="predict", choices=["fly", "predict", "write"])
    ap.add_argument("--speedup", type=float, default=20)
    ap.add_argument("--log", type=Path)
    args = ap.parse_args()
    if args.action in ("fly", "write") or not WAYPOINTS.exists():
        mission().to_waypoints(WAYPOINTS)
        print(f"mission: {WAYPOINTS}")
    if args.action == "fly":
        fly(args.speedup, HERE / "logs")
    elif args.action == "predict":
        log = args.log or sorted((HERE / "logs").glob("sitl_mission_*.bin"))[-1]
        predict(log)


if __name__ == "__main__":
    main()
