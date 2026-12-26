"""A scripted path flown in ArduPlane SITL against the simulator's Pattern.

The mission (sitl_pattern.waypoints, written by this script) has two
NAV_SCRIPT_TIME items flown by a Lua script (scripts/pattern_circles.lua):
circles of a fixed radius about where the item starts, at an airspeed and
height given in the item, for the item's time. acdesign cannot read a script,
so the simulator flies each as the `Pattern` that describes it
(waypoints.circles_script: the same centre, radius, airspeed, height and
time). Between them: a climb, legs at 18 m/s and RTL, at the 4000 m site of
sitl_calibration_flight.py in a 5 m/s westerly.

    python examples/sitl/sitl_pattern.py fly   # fly it in ArduPlane SITL with the script, keep the log in logs/
    python examples/sitl/sitl_pattern.py       # predict it and compare with the newest log

The prediction uses the SITL plane's model (sitl_plane_model.json) and SITL's
parameters, wind and battery, as sitl_mission.py does. It is compared item by
item over the mission flown in AUTO, and for each script item the path SITL
flew (radius about the centre, height, airspeed, bank) against the Pattern.
The comparison is saved as sitl_pattern_comparison.csv (a SITL output,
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
from sitl_mission import WIND, sitl_battery

from acdesign.flightlog import FlightLog, LogSetup, flight_state
from acdesign.mission.environment import MissionEnvironment, Site, WindProfile
from acdesign.mission.feasibility import feasibility
from acdesign.mission.replay import airborne, compare_by_item
from acdesign.mission.simulator import SimSettings, Simulator
from acdesign.mission.waypoints import (
    DO_CHANGE_SPEED, NAV_SCRIPT_TIME, RTL, TAKEOFF, WAYPOINT, Mission, MissionItem, circles_script, read_waypoints,
)  # fmt: skip
from acdesign.performance.model import PerformanceModel

HERE = Path(__file__).parent
WAYPOINTS = HERE / "sitl_pattern.waypoints"
SCRIPT = HERE / "scripts" / "pattern_circles.lua"
MODEL = HERE / "sitl_plane_model.json"
OUT = HERE / "sitl_pattern_comparison.csv"
REL = 3
SCRIPTS = {1: circles_script}
# the script items: (centre north, east m), seconds, radius m (negative anticlockwise), EAS m/s, height m above home
PATTERNS = [((2000, 0), 480, 150.0, 16.0, 400), ((2000, 2500), 480, -250.0, 22.0, 500)]


def mission() -> Mission:
    from sitl_calibration_flight import HOME, offset

    def ll(dn, de):
        lat, lon = offset(dn, de)
        return lat / 1e7, lon / 1e7

    items = [MissionItem(0, WAYPOINT, 0, (0, 0, 0, 0), HOME[0], HOME[1], HOME[2]),
             MissionItem(1, TAKEOFF, REL, (15, 0, 0, 0), *ll(0, 0), 300),
             MissionItem(2, DO_CHANGE_SPEED, REL, (0, 18, -1, 0), 0, 0, 0)]  # fmt: skip
    for (dn, de), secs, radius, eas, height in PATTERNS:
        items.append(MissionItem(len(items), WAYPOINT, REL, (0, 0, 0, 0), *ll(dn, de), height))
        # NAV_SCRIPT_TIME: param1 command, param2 timeout (0: none), param3 radius, param4 airspeed, x height
        # (the lat column), y duration (the lon column): the script ends the item
        items.append(MissionItem(len(items), NAV_SCRIPT_TIME, REL, (1, 0, radius, eas), height, secs, 0))
    items.append(MissionItem(len(items), WAYPOINT, REL, (0, 0, 0, 0), *ll(0, 2500), 300))
    items.append(MissionItem(len(items), RTL, REL, (0, 0, 0, 0), 0, 0, 0))
    return Mission(g.GPS(*HOME[:3]), items, "sitl_pattern")


def upload_items(m: Mission) -> list[tuple]:
    """(command, frame, p1-4, x, y, z) for MISSION_ITEM_INT: x and y are 1e7
    degrees, except for NAV_SCRIPT_TIME, whose x and y are its arguments."""
    out = []
    for it in m.items:
        if it.command == NAV_SCRIPT_TIME:
            out.append((it.command, it.frame, *it.params, int(it.lat), int(it.lon), 0))
        else:
            out.append((it.command, it.frame if it.seq else 0, *it.params, int(round(it.lat * 1e7)),
                        int(round(it.lon * 1e7)), it.alt))  # fmt: skip
    return out


def fly(speedup: float, out_dir: Path) -> Path:
    from pymavlink import mavutil
    from sitl_calibration_flight import ARDUPILOT, HOME, arm, set_param, upload

    m_ = read_waypoints(WAYPOINTS)
    binary = ARDUPILOT / "build" / "sitl" / "bin" / "arduplane"
    defaults = ARDUPILOT / "Tools" / "autotest" / "models" / "plane.parm"
    run = Path(tempfile.mkdtemp(prefix="sitl_"))
    (run / "scripts").mkdir()
    shutil.copy(SCRIPT, run / "scripts" / SCRIPT.name)
    extra = run / "scripting.parm"
    extra.write_text("SCR_ENABLE 1\nLOG_DISARMED 0\n")
    sitl = subprocess.Popen(
        [str(binary), "--model", "plane", "--speedup", str(speedup), "--wipe", "--defaults", f"{defaults},{extra}",
         "--home", ",".join(map(str, HOME)), "-I0"],
        cwd=run, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )  # fmt: skip
    rtl_seq = max(it.seq for it in m_.items)
    try:
        time.sleep(2)
        m = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)
        m.wait_heartbeat(timeout=30)
        set_param(m, "SIM_WIND_SPD", WIND[0])
        set_param(m, "SIM_WIND_DIR", WIND[1])
        upload(m, upload_items(m_))
        print(f"mission uploaded, SITL in {run}")
        armed, t_rtl, seq = False, None, 0
        while True:
            msg = m.recv_match(type=["GLOBAL_POSITION_INT", "MISSION_CURRENT", "STATUSTEXT"], blocking=True, timeout=10)
            if msg is None:
                raise TimeoutError("no messages from SITL")
            if msg.get_type() == "STATUSTEXT":
                if "pattern" in msg.text.lower() or "lua" in msg.text.lower():
                    print(f"SITL: {msg.text}")
                continue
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
    dest = out_dir / f"sitl_pattern_{time.strftime('%Y%m%d_%H%M%S')}.bin"
    shutil.copy(logs[-1], dest)
    shutil.rmtree(run)
    print(f"log: {dest} ({dest.stat().st_size / 1e6:.0f} MB)")
    return dest


def path_check(state: pd.DataFrame, run_data: pd.DataFrame, legs: list, home: g.GPS) -> pd.DataFrame:
    """For each script item: SITL's path (radius about the centre, height,
    EAS, bank) against the simulator's, after the first 60 s (getting onto the
    circle)."""
    rows = []
    for leg in legs:
        if getattr(leg, "name", "") != "circles script":
            continue
        log = state[(state["mode"] == 10) & (state.mission_item == leg.item)]
        d = g.GPS(log.lat.to_numpy(), log.lon.to_numpy(), log.alt.to_numpy()) - home
        lx, ly = d.y, d.x
        sim = run_data[run_data["item"] == leg.item]
        for src, t, x, y, h, eas, roll in (
            ("SITL", log.t.to_numpy(), lx, ly, log.alt.to_numpy() - home.alt[0], (log.eas / log.airspeed_scale).to_numpy(),
             log.roll.to_numpy()),
            ("simulator", sim.t.to_numpy(), sim.x.to_numpy(), sim.y.to_numpy(), sim.height.to_numpy(),
             (sim.airspeed * np.sqrt(sim.rho / 1.225)).to_numpy(), sim.roll.to_numpy()),
        ):  # fmt: skip
            on = t > t[0] + 60
            r = np.hypot(x[on] - leg.x, y[on] - leg.y)
            rows.append(dict(item=leg.item, source=src, radius_set=abs(leg.radius), radius=np.median(r),
                             radius_p10=np.percentile(r, 10), radius_p90=np.percentile(r, 90),
                             height_set=leg.height_min - home.alt[0], height=np.median(h[on]), eas_set=leg.airspeed,
                             eas=np.median(eas[on]), bank_deg=np.degrees(np.median(np.abs(roll[on]))),
                             seconds=t[-1] - t[0]))  # fmt: skip
    return pd.DataFrame(rows)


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
    legs = m.legs(settings.loiter_radius, settings.rtl_altitude, scripts=SCRIPTS)
    sim = Simulator(model, sitl_battery(p), env, settings)
    fly_ = state[airborne(state)]
    run = sim.run(legs, heading0=float(fly_.yaw.iloc[0]))
    print(f"{log_path.name}: simulated {run.summary['duration'] / 60:.1f} min ({run.reason}); model {model.name}")

    c = compare_by_item(run.data, state)
    c = c[c["item"] < max(it.seq for it in m.items)]  # RTL: the log loiters at home, the simulation lands
    c.to_csv(OUT, index=False, float_format="%.4g")
    print(c.round(2).to_string(index=False))
    scripted = c[c["item"].isin([leg.item for leg in legs if getattr(leg, "name", "") == "circles script"])]
    for label, t in (("all items flown in AUTO", c), ("the script items", scripted),
                     ("from the second leg", c[c["item"] > c["item"].min()])):  # fmt: skip
        t = t[["log_duration", "sim_duration", "log_load", "sim_load"]].sum()
        print(f"{label}: time {t.log_duration / 60:.1f} min SITL, {t.sim_duration / 60:.1f} predicted; energy "
              f"{t.log_load:.2f} Wh SITL, {t.sim_load:.2f} predicted (SITL / predicted {t.log_load / t.sim_load:.3f})")  # fmt: skip
    pc = path_check(state, run.data, legs, home)
    print("\nThe script's path in SITL against the Pattern in the simulator (after the first 60 s of each item):")
    print(pc.round(2).to_string(index=False))
    rep = feasibility(sim, legs, heading0=float(fly_.yaw.iloc[0]))
    print("\nFeasibility (SITL battery: no capacity limit, so no reserve)")
    print(rep.to_markdown())
    return c, pc, run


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
        log = args.log or sorted((HERE / "logs").glob("sitl_pattern_*.bin"))[-1]
        predict(log)


if __name__ == "__main__":
    main()
