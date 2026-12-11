"""Fly a calibration flight in ArduPlane SITL and keep its log.

The flight is the kind the performance model is fitted to: long straight legs
at airspeeds from 12 to 24 m/s, with the motor cut (THR_MAX = 0) for 40 s in
every two minutes so the aircraft glides. It takes off at a high site (4000 m,
like the February campaign in Chile) so the log exercises the density handling.

Needs an ArduPilot checkout with SITL built (`./waf configure --board sitl &&
./waf plane`), found from ARDUPILOT (default ~/source/ardupilot), and pymavlink
(`acdesign[flight]`). The log is copied to logs/ next to this script (not
committed: regenerate it).

    python examples/sitl/sitl_calibration_flight.py [--speedup 20] [--minutes 45]
"""

import argparse
import math
import os
import shutil
import subprocess
import tempfile
import time
from pathlib import Path

from pymavlink import mavutil

HERE = Path(__file__).parent
ARDUPILOT = Path(os.environ.get("ARDUPILOT", Path.home() / "source" / "ardupilot"))
HOME = (-22.95, -67.80, 4000.0, 90.0)  # lat, lon, alt AMSL, heading: Chilean altiplano, a stand-in site
SPEEDS = (12, 14, 16, 18, 20, 22, 24)  # m/s
LEG = 3000.0  # m
ALT = 300.0  # m above home
GLIDE, CYCLE = 40.0, 120.0  # s of glide in every cycle


def offset(dn: float, de: float) -> tuple[int, int]:
    lat = HOME[0] + dn / 6371000 * 180 / math.pi
    lon = HOME[1] + de / (6371000 * math.cos(math.radians(HOME[0]))) * 180 / math.pi
    return int(lat * 1e7), int(lon * 1e7)


def mission() -> list[tuple]:
    """(command, frame, p1, p2, p3, p4, lat, lon, alt) items, item 0 is home."""
    rel = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
    C = mavutil.mavlink
    lat0, lon0 = offset(0, 0)
    items = [(C.MAV_CMD_NAV_WAYPOINT, C.MAV_FRAME_GLOBAL_INT, 0, 0, 0, 0, lat0, lon0, HOME[2])]
    items.append((C.MAV_CMD_NAV_TAKEOFF, rel, 15, 0, 0, 0, lat0, lon0, ALT))
    first = len(items)
    for s in SPEEDS:
        items.append((C.MAV_CMD_DO_CHANGE_SPEED, rel, 0, s, -1, 0, 0, 0, 0))
        items.append((C.MAV_CMD_NAV_WAYPOINT, rel, 0, 0, 0, 0, *offset(300, LEG / 2), ALT))
        items.append((C.MAV_CMD_NAV_WAYPOINT, rel, 0, 0, 0, 0, *offset(-300, -LEG / 2), ALT))
    items.append((C.MAV_CMD_DO_JUMP, rel, first, 3, 0, 0, 0, 0, 0))
    items.append((C.MAV_CMD_NAV_RETURN_TO_LAUNCH, rel, 0, 0, 0, 0, 0, 0, 0))
    return items


def upload(m, items):
    m.mav.mission_count_send(m.target_system, m.target_component, len(items), mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
    while True:
        msg = m.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"], blocking=True, timeout=10)
        if msg is None:
            raise TimeoutError("mission upload: no request from the vehicle")
        if msg.get_type() == "MISSION_ACK":
            if msg.type != mavutil.mavlink.MAV_MISSION_ACCEPTED:
                raise RuntimeError(f"mission rejected: {msg.type}")
            return
        cmd, frame, p1, p2, p3, p4, x, y, z = items[msg.seq]
        m.mav.mission_item_int_send(
            m.target_system, m.target_component, msg.seq, frame, cmd, 0, 1, p1, p2, p3, p4, x, y, z,
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
        )


def set_param(m, name: str, value: float):
    m.mav.param_set_send(m.target_system, m.target_component, name.encode(), value, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)


def arm(m, force_disarm: bool = False):
    m.mav.command_long_send(
        m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
        0 if force_disarm else 1, 21196, 0, 0, 0, 0, 0,
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--speedup", type=float, default=20)
    ap.add_argument("--minutes", type=float, default=45, help="simulated flight time")
    ap.add_argument("--out", type=Path, default=HERE / "logs")
    args = ap.parse_args()

    binary = ARDUPILOT / "build" / "sitl" / "bin" / "arduplane"
    defaults = ARDUPILOT / "Tools" / "autotest" / "models" / "plane.parm"
    run = Path(tempfile.mkdtemp(prefix="sitl_"))
    sitl = subprocess.Popen(
        [str(binary), "--model", "plane", "--speedup", str(args.speedup), "--wipe", "--defaults", str(defaults),
         "--home", ",".join(map(str, HOME)), "-I0"],
        cwd=run, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )  # fmt: skip
    try:
        time.sleep(2)
        m = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)
        m.wait_heartbeat(timeout=30)
        set_param(m, "LOG_DISARMED", 0)
        set_param(m, "THR_MAX", 100)
        upload(m, mission())
        print(f"mission uploaded, SITL in {run}")

        boot = lambda: m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=10)  # noqa: E731
        armed, t_armed = False, None
        glide = False
        while True:
            pos = boot()
            if pos is None:
                raise TimeoutError("no position from SITL")
            t = pos.time_boot_ms / 1000
            if not armed:
                if t > 30:  # let GPS and the EKF settle
                    m.set_mode("AUTO")
                    arm(m)
                    hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=5)
                    if hb and hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                        armed, t_armed = True, t
                        print(f"armed at {t:.0f} s")
                continue
            flight = t - t_armed
            if flight > args.minutes * 60:
                break
            # glide for GLIDE s in every CYCLE once at height
            want_glide = pos.relative_alt / 1000 > ALT - 60 and (flight % CYCLE) < GLIDE
            if want_glide != glide:
                set_param(m, "THR_MAX", 0 if want_glide else 100)
                glide = want_glide
            if int(flight) % 300 == 0:
                print(f"{flight / 60:5.1f} min, {pos.relative_alt / 1000:5.0f} m, glide {glide}")
        arm(m, force_disarm=True)
        time.sleep(5)
    finally:
        sitl.terminate()
        sitl.wait(10)
    logs = sorted((run / "logs").glob("*.BIN"), key=lambda p: p.stat().st_mtime)
    if not logs:
        raise RuntimeError(f"SITL wrote no log in {run}/logs")
    args.out.mkdir(exist_ok=True)
    dest = args.out / f"sitl_calibration_{time.strftime('%Y%m%d_%H%M%S')}.bin"
    shutil.copy(logs[-1], dest)
    shutil.rmtree(run)
    print(f"log: {dest} ({dest.stat().st_size / 1e6:.0f} MB)")


if __name__ == "__main__":
    main()
