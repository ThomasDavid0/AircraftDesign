"""Fly the SITL mission with its telemetry going out over UDP, for the live tool.

ArduPlane SITL flies sitl_mission.waypoints (see sitl_mission.py) at the 4000 m
site, and sends telemetry to the live tool in one of two ways:

- `--via sitl` (default): SITL's own UDP output, SERIAL1 to udp 127.0.0.1:14550,
  at about the rates Mission Planner asks for (MAV2_* stream rates: attitude
  and VFR_HUD 4 Hz, the rest 2 Hz);
- `--via mp`: SITL sends to Mission Planner on UDP 14551 (CONNECT: UDP, port
  14551), and Mission Planner's MAVLink mirror (Ctrl-F, MAVLink, UDP Client,
  127.0.0.1 port 14550, Write unticked) sends what it receives on to 14550.
  The harness waits `--wait` seconds before arming, to set that up.

The harness itself flies the aircraft over TCP 5760 (upload, arm, AUTO); that
is only the test rig: the live tool only listens. With `--record FILE` it also
records the telemetry of a third port (SERIAL2, UDP 14560) as a .tlog, acting as
the ground station there (it downloads the parameters and the mission, as
Mission Planner does on connecting), which is how the FlightData test tlog was
made.

    python examples/sitl/sitl_live.py fly [--speedup 1] [--minutes 30] [--record t.tlog]
    acdesign-live --listen udpin:0.0.0.0:14550 --model examples/sitl/sitl_plane_model.json \\
        --waypoints examples/sitl/sitl_mission.waypoints     # in another terminal
"""

import argparse
import shutil
import subprocess
import tempfile
import threading
import time
from pathlib import Path

from pymavlink import mavutil
from sitl_calibration_flight import ARDUPILOT, HOME, arm, set_param, upload
from sitl_mission import WAYPOINTS, WIND

from acdesign.mission.waypoints import read_waypoints

HERE = Path(__file__).parent
RATES = dict(EXTRA1=4, EXTRA2=4, EXTRA3=2, POSITION=2, EXT_STAT=2, RAW_SENS=2, RC_CHAN=2)  # Hz


def record(port: int, path: Path, stop: threading.Event):
    """Act as a ground station on udp `port`: request the streams, download the
    parameters and the mission, and write everything received as a .tlog."""
    from flightdata.flight.mavlink import tlog_bytes

    m = mavutil.mavlink_connection(f"udpin:127.0.0.1:{port}", source_system=255, source_component=190)
    m.wait_heartbeat(timeout=60)
    m.target_system, m.target_component = 1, 1
    m.mav.param_request_list_send(m.target_system, m.target_component)
    asked_mission, params, t_ask = False, set(), time.time()
    t_hb = 0.0
    with open(path, "wb") as f:
        while not stop.is_set():
            msg = m.recv_match(blocking=True, timeout=0.5)
            now = time.time()
            if now - t_hb > 1:
                m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                t_hb = now
            if msg is None or msg.get_type() == "BAD_DATA":
                continue
            f.write(tlog_bytes(msg, now))
            typ = msg.get_type()
            if typ == "PARAM_VALUE" and msg.param_index < msg.param_count:
                params.add(msg.param_index)
                if len(params) == msg.param_count and not asked_mission:
                    m.mav.mission_request_list_send(m.target_system, m.target_component)
                    asked_mission = True
            if not asked_mission and now - t_ask > 10:  # ask again for the parameters still missing
                m.mav.param_request_list_send(m.target_system, m.target_component)
                t_ask = now
            elif typ == "MISSION_COUNT":
                for i in range(msg.count):
                    m.mav.mission_request_int_send(m.target_system, m.target_component, i)
                m.mav.mission_ack_send(m.target_system, m.target_component, 0)


def fly(speedup: float, minutes: float, via: str, out: str, record_path: Path | None, wait: float = 30.0) -> Path:
    m_ = read_waypoints(WAYPOINTS)
    items = [(it.command, it.frame if it.seq else 0, *it.params, int(it.lat * 1e7), int(it.lon * 1e7), it.alt)
             for it in m_.items]  # fmt: skip
    binary = ARDUPILOT / "build" / "sitl" / "bin" / "arduplane"
    defaults = ARDUPILOT / "Tools" / "autotest" / "models" / "plane.parm"
    run = Path(tempfile.mkdtemp(prefix="sitl_live_"))
    # stream rates are read at boot: SERIALn's are MAV{n+1}_* in ArduPilot 4.7 (SRn_* before)
    rates = run / "rates.parm"
    rates.write_text("".join(f"MAV{n + 1}_{k} {v}\n" for n in (0, 1, 2) for k, v in RATES.items())
                     # flat ground: a ground station supplies terrain (Mission Planner does), and the site is in hills
                     + "TERRAIN_ENABLE 0\nSIM_TERRAIN 0\n")
    args = [str(binary), "--model", "plane", "--speedup", str(speedup), "--wipe", "--defaults", f"{defaults},{rates}",
            "--home", ",".join(map(str, HOME)), "-I0"]  # fmt: skip
    args += ["--serial1", f"udpclient:{out}" if via == "sitl" else "udpclient:127.0.0.1:14551"]
    if record_path is not None:
        args += ["--serial2", "udpclient:127.0.0.1:14560"]
    sitl = subprocess.Popen(args, cwd=run, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    stop = threading.Event()
    rec = None
    try:
        time.sleep(2)
        m = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=250)
        m.wait_heartbeat(timeout=30)
        m.target_component = 1
        while True:  # at real time, the mission store is not ready for a few seconds after boot
            msg = m.recv_match(type="SYSTEM_TIME", blocking=True, timeout=30)
            if msg is None or msg.time_boot_ms > 10000:
                break
        set_param(m, "LOG_DISARMED", 0)
        set_param(m, "SIM_WIND_SPD", WIND[0])
        set_param(m, "SIM_WIND_DIR", WIND[1])
        set_param(m, "SIM_BATT_CAP_AH", 5.0)  # a 3S 5 Ah pack, as sitl_aircraft.json has it
        set_param(m, "BATT_CAPACITY", 5000)
        upload(m, items)
        if record_path is not None:
            rec = threading.Thread(target=record, args=(14560, record_path, stop), daemon=True)
            rec.start()
        print(f"mission uploaded; SITL in {run}, telemetry to {out if via == 'sitl' else 'Mission Planner on udp 14551'}",
              flush=True)  # fmt: skip
        armed, t_rtl, seq = False, None, 0
        rtl_seq = max(it.seq for it in m_.items)
        t_end = None
        while True:
            msg = m.recv_match(type=["GLOBAL_POSITION_INT", "MISSION_CURRENT"], blocking=True, timeout=60)
            if msg is None:
                if sitl.poll() is None:
                    continue  # SITL busy (a ground station connecting): wait on
                raise TimeoutError("no messages from SITL")
            if msg.get_type() == "MISSION_CURRENT":
                seq = msg.seq
                continue
            t = msg.time_boot_ms / 1000
            if not armed:
                if t > wait:
                    m.set_mode("AUTO")
                    arm(m)
                    hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=5)
                    armed = bool(hb and hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    t_end = t + minutes * 60
                continue
            if seq == rtl_seq and t_rtl is None:
                t_rtl = t
                print(f"RTL at {t:.0f} s")
            if (t_rtl is not None and t - t_rtl > 120) or t > t_end:
                break
        arm(m, force_disarm=True)
        time.sleep(3)
    finally:
        stop.set()
        if rec is not None:
            rec.join(3)
        sitl.terminate()
        sitl.wait(10)
    logs = sorted((run / "logs").glob("*.BIN"), key=lambda p: p.stat().st_mtime)
    (HERE / "logs").mkdir(exist_ok=True)
    dest = HERE / "logs" / f"sitl_live_{time.strftime('%Y%m%d_%H%M%S')}.bin"
    if logs:
        shutil.copy(logs[-1], dest)
        print(f"log: {dest} ({dest.stat().st_size / 1e6:.0f} MB)")
    if record_path is not None:
        print(f"tlog: {record_path} ({record_path.stat().st_size / 1e6:.1f} MB)")
    shutil.rmtree(run)
    return dest


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("action", choices=["fly"])
    ap.add_argument("--speedup", type=float, default=1)
    ap.add_argument("--minutes", type=float, default=60, help="stop this long after arming at the latest")
    ap.add_argument("--via", choices=["sitl", "mp"], default="sitl")
    ap.add_argument("--out", default="127.0.0.1:14550", help="where SITL sends its telemetry (--via sitl)")
    ap.add_argument("--record", type=Path, help="also record a .tlog (as a ground station on UDP 14560)")
    ap.add_argument("--wait", type=float, default=30, help="seconds after boot before arming")
    a = ap.parse_args()
    fly(a.speedup, a.minutes, a.via, a.out, a.record, a.wait)


if __name__ == "__main__":
    main()
