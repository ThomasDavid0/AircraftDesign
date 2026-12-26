"""A simulated test day: an aircraft file's test flights in ArduPlane SITL, with
its telemetry going to the live tool as on the day.

    python examples/sitl/sitl_test_day.py powered [--speedup 1]   # the calibration mission
    python examples/sitl/sitl_test_day.py glides                  # legs with the motor cut 40 s in every 100
    acdesign-live --aircraft FILE --waypoints local/sitl/calibration.waypoints --listen udpin:0.0.0.0:14555  # meanwhile

SITL's own aerodynamics fly it, not acdesign's: its plane model with the wing,
drag polar and mass given here (SITL's "heavy" plane, 8 kg, so the aircraft file
used is a copy at that mass), its autopilot, EKF, sensors and .BIN log. What is
made up on purpose, so that acdesign-fit has something to find: the drag is
`DRAG` times the model's likely polar, and the airspeed sensor's ratio is wrong by
`SCALE` (by SITL's own truth the logged airspeed then reads 1.065 low). SITL's
current is 50 A x throttle^2, whatever the airspeed, and its thrust no
propeller's: `CURRENT_SCALE` makes the overall efficiency plausible, but don't
expect the fitted propulsion to hold over the airspeeds as an aircraft's should.
The rig lowers the pack's voltage as charge is drawn, which SITL's plane does
not, and a second battery monitor gives a steady solar current.

What goes wrong in the field, all optional:
    --drop 300:30          no telemetry for 30 s from 300 s (of the flight's time)
    --reboot 600           the autopilot restarts then (SITL puts the aircraft back on the ground)
    --swap-battery 180:300 out of contact from 180 s; the battery is changed, and the link is back 300 s after the
                           aircraft is switched on again (so it can be past the first clock). Then it flies again
    --charge 0.6           what is in the (first) battery at the start
    --no-solar-monitor     the second monitor is not set up
    --swap-monitors        load and solar monitors the wrong way round

Outputs go to local/sitl/ (ignored by git). Needs the arduplane SITL binary:
ARDUPLANE, or an ArduPilot build as for sitl_calibration_flight.py. ArduPilot
publishes one at firmware.ardupilot.org/Plane/stable/SITL_x86_64_linux_gnu; with
it, give --defaults the plane.parm of Tools/autotest/models in ArduPilot's source.
"""

import argparse
import json
import os
import shutil
import socket
import subprocess
import tempfile
import threading
import time
from dataclasses import replace
from pathlib import Path

import geometry as g
import numpy as np
from pymavlink import mavutil
from sitl_calibration_flight import ARDUPILOT, arm, set_param, upload

from acdesign.flighttest.cards import calibration_mission, test_airspeeds
from acdesign.flighttest.rehearse import Truth, true_model
from acdesign.live.monitor import Aircraft
from acdesign.mission.waypoints import DO_CHANGE_SPEED, Mission

ROOT = Path(__file__).parents[2]
AIRCRAFT = ROOT / "examples" / "solar_plane" / "mace2" / "mace2_aircraft.json"
OUT = ROOT / "local" / "sitl"
HOME = (52.0, -1.0, 100.0)
WIND = (4.0, 250.0)  # m/s, from degrees
MASS = 8.0  # kg, of SITL's "heavy" plane
DRAG, SCALE = 1.15, 1.05
SOLAR_CURRENT = 1.3  # A
AVIONICS = 12.0  # W
CURRENT_SCALE = 1.3  # measured over SITL's own current
GLIDE, CYCLE = 40.0, 100.0  # s
THR_MAX = 60.0  # %, once flying: SITL's current goes with the square of the throttle
RATES = dict(EXTRA1=4, EXTRA2=4, EXTRA3=2, POSITION=2, EXT_STAT=2, RAW_SENS=2, RC_CHAN=1)  # Hz


def aircraft_file(source: Path) -> Path:
    """The aircraft file at SITL's mass, in OUT."""
    c = json.loads(source.read_text(encoding="utf-8"))
    c["model"] = str((source.parent / c["model"]).resolve())
    c["mass"] = MASS
    out = OUT / "aircraft.json"
    out.write_text(json.dumps(c, indent=2) + "\n", encoding="utf-8")
    return out


def airframe(ac: Aircraft) -> dict:
    """SITL's plane coefficients: this wing and DRAG x this polar. SITL takes
    moments as angular accelerations, so they are scaled to give at 12 m/s what
    its own small plane has at 22 m/s."""
    m = replace(ac.model, mass=MASS)
    polar = true_model(m, ac.props, Truth(drag=DRAG)).polars["likely"]
    s, c = m.S, m.chord
    b = s / c
    q = (22 / 12) ** 2
    lat, lon = q * 0.45 * 1.88 / (s * b), q * 0.45 * 0.24 / (s * c)
    rate_b, rate_c = (1.88 / b) * (12 / 22), (0.24 / c) * (12 / 22)
    return dict(
        s=s, b=b, c=c, c_drag_p=polar.cd0, oswald=1 / (np.pi * polar.k * b**2 / s), c_lift_0=0.4, c_lift_a=5.0,
        c_y_b=-0.98 * 0.3, c_l_b=-0.12 * lat, c_l_deltaa=0.25 * lat, c_l_deltar=-0.037 * lat, c_l_p=-1.0 * lat * rate_b,
        c_l_r=0.14 * lat * rate_b, c_n_b=0.25 * lat, c_n_deltar=0.1 * lat, c_n_p=0.022 * lat * rate_b,
        c_n_r=-1.0 * lat * rate_b, c_m_0=0.045 * lon, c_m_a=-0.7 * lon, c_m_q=-20 * lon * rate_c, c_m_deltae=1.0 * lon,
        CGOffset=[-0.15 * 2 / MASS, 0.0, -0.05 * 2 / MASS],
    )  # fmt: skip


def parameters(ac: Aircraft, speeds, a) -> dict:
    cells = ac.battery.cells
    load = dict(MONITOR=4, VOLT_PIN=13, CURR_PIN=12, VOLT_MULT=10.1, AMP_PERVLT=17 * CURRENT_SCALE,
                AMP_OFFSET=-AVIONICS / (cells * 3.9) / (17 * CURRENT_SCALE), CAPACITY=ac.battery.capacity * 1000)  # fmt: skip
    solar = dict(MONITOR=4, VOLT_PIN=13, CURR_PIN=14, VOLT_MULT=10.1, AMP_PERVLT=0.1, AMP_OFFSET=-SOLAR_CURRENT / 0.1)
    first, second = (solar, load) if a.swap_monitors else (load, solar)
    if a.no_solar_monitor:
        second = dict(MONITOR=0)
    p = {f"BATT_{k}": v for k, v in first.items()} | {f"BATT2_{k}": v for k, v in second.items()}
    p |= {f"MAV{n}_{k}": v for n in (1, 2) for k, v in RATES.items()}
    return p | dict(
        AIRSPEED_MIN=float(speeds[0]) - 1, AIRSPEED_MAX=float(speeds[-1]) + 5, AIRSPEED_CRUISE=float(np.median(speeds)),
        ROLL_LIMIT_DEG=30, WP_LOITER_RAD=80, WP_RADIUS=30, TRIM_THROTTLE=20, TECS_CLMB_MAX=1, TECS_SINK_MIN=0.8,
        TECS_SINK_MAX=3, TECS_SPDWEIGHT=1.0, TKOFF_ROTATE_SPD=9,
        # a big light wing: slower in pitch and height than the small plane plane.parm is tuned for
        SCALING_SPEED=8, PTCH2SRV_TCONST=0.7, PTCH2SRV_RMAX_UP=20, PTCH2SRV_RMAX_DN=20, TECS_TIME_CONST=10, TECS_VERT_ACC=2,
        TERRAIN_ENABLE=0, SIM_TERRAIN=0, SIM_WIND_SPD=WIND[0], SIM_WIND_DIR=WIND[1],
        SIM_BATT_VOLTAGE=float(ac.battery.voltage(a.charge, 0.0)), SIM_BATT_CAP_AH=0, LOG_DISARMED=0, LOG_BITMASK=65535,
        # the sensor's pressure is right and the ratio is wrong, as on an uncalibrated aircraft
        SIM_ARSPD_RATIO=1.99, ARSPD_RATIO=1.99 / SCALE**2, FS_LONG_ACTN=0, THR_FAILSAFE=0, BATT_FS_LOW_ACT=0,
    )  # fmt: skip


def glide_mission(home: g.GPS, speeds, height: float = 150.0) -> Mission:
    """Long legs into and down the wind at each airspeed, for the motor to be cut on."""
    m = calibration_mission(home, speeds, height=height, leg=2400.0, course=WIND[1], laps=2)
    return Mission(m.home, m.items, "glides")


def to_items(m: Mission) -> list[tuple]:
    out = []
    for it in m.items:
        p = list(it.params)
        if it.command == DO_CHANGE_SPEED:
            p[2] = -1  # leave the throttle alone
        out.append((it.command, it.frame if it.seq else 0, *p, int(it.lat * 1e7), int(it.lon * 1e7), it.alt))
    return out


class Relay:
    """Mission Planner's place in the chain: passes SITL's telemetry on to the
    live tool, except during the drops (start, length in s of the vehicle's clock)."""

    def __init__(self, port: int, out: str, drops):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port))
        self.sock.settimeout(0.5)
        host, p = out.rsplit(":", 1)
        self.out, self.drops, self.clock, self.stop = (host, int(p)), drops, 0.0, threading.Event()
        self.silent = False
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while not self.stop.is_set():
            try:
                data, _ = self.sock.recvfrom(4096)
            except TimeoutError:
                continue
            if not self.silent and not any(t <= self.clock < t + n for t, n in self.drops):
                self.sock.sendto(data, self.out)


def binary() -> Path:
    b = Path(os.environ.get("ARDUPLANE", ARDUPILOT / "build" / "sitl" / "bin" / "arduplane"))
    if not b.is_file():
        raise SystemExit(f"no arduplane SITL at {b}: set ARDUPLANE (see this script's docstring)")
    return b.resolve()


def fly(a) -> Path:
    OUT.mkdir(parents=True, exist_ok=True)
    ac = Aircraft.from_json(aircraft_file(a.aircraft))
    home = g.GPS(*HOME)
    speeds = test_airspeeds(ac.model, MASS, HOME[2] + 100, 4)
    m_ = calibration_mission(home, speeds, course=WIND[1]) if a.flight == "powered" else glide_mission(home, speeds)
    m_.to_waypoints(OUT / ("calibration.waypoints" if a.flight == "powered" else "glides.waypoints"))
    run = Path(tempfile.mkdtemp(prefix="sitl_day_"))
    (run / "airframe.json").write_text(json.dumps(airframe(ac)))
    (run / "day.parm").write_text("".join(f"{k} {v:.6g}\n" for k, v in parameters(ac, speeds, a).items()))
    shutil.copy(run / "day.parm", OUT / "sitl.param")
    port = 5760 + 10 * a.instance
    mirror = 14600 + a.instance
    relay = Relay(mirror, a.out, a.drop)

    def boot(wipe: bool):
        args = [str(binary()), "--model", "plane-heavy-bungee:airframe.json", "--speedup", str(a.speedup), "--defaults",
                f"{a.defaults.resolve()},{run / 'day.parm'}", "--home", f"{HOME[0]},{HOME[1]},{HOME[2]},{WIND[1]}",
                f"-I{a.instance}", "--serial1", f"udpclient:127.0.0.1:{mirror}", "--start-time", str(a.start)]  # fmt: skip
        p = subprocess.Popen(args + (["--wipe"] if wipe else []), cwd=run, stdout=(run / "sitl.txt").open("a"),
                             stderr=subprocess.STDOUT)  # fmt: skip
        time.sleep(2)
        m = mavutil.mavlink_connection(f"tcp:127.0.0.1:{port}", source_system=250, retries=20)
        m.wait_heartbeat(timeout=30)
        m.target_component = 1
        m.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)
        return p, m

    sitl, m = boot(True)
    start, used, soc, t_volt, t_last = a.charge, 0.0, a.charge, 0.0, None
    t0, seq, cut, done, rebooted = None, 0, None, None, False
    last = max(it.seq for it in m_.items)
    uploaded, t_print = False, 0.0
    try:
        while True:
            msg = m.recv_match(type=["GLOBAL_POSITION_INT", "MISSION_CURRENT", "BATTERY_STATUS", "STATUSTEXT", "VFR_HUD"],
                               blocking=True, timeout=60)  # fmt: skip
            if msg is None:
                raise TimeoutError(f"no messages from SITL: see {run / 'sitl.txt'}")
            kind = msg.get_type()
            if kind == "STATUSTEXT":
                print(f"  autopilot: {msg.text}", flush=True)
            elif kind == "MISSION_CURRENT":
                seq = msg.seq
            elif kind == "VFR_HUD" and relay.clock > t_print + 60:
                t_print = relay.clock
                print(f"{t_print:6.0f} s  item {seq}, {msg.alt - HOME[2]:.0f} m up, {msg.airspeed:.1f} m/s, throttle {msg.throttle}%, "
                      f"charge {soc:.0%}", flush=True)  # fmt: skip
            elif kind == "BATTERY_STATUS" and msg.id == (1 if a.swap_monitors else 0) and t0 is not None and t_last is not None:
                net = msg.current_battery / 100 - (0 if a.no_solar_monitor else SOLAR_CURRENT)
                used += max(relay.clock - t_volt, 0) * net / 3600
                t_volt = relay.clock
                new = float(np.clip(start - used / ac.battery.capacity, 0.05, 1))
                if abs(new - soc) > 0.002:
                    soc = new
                    set_param(m, "SIM_BATT_VOLTAGE", float(ac.battery.voltage(soc, 0.0)))
            if kind != "GLOBAL_POSITION_INT":
                continue
            t = t_last = relay.clock = msg.time_boot_ms / 1000
            if relay.silent and t > a.swap_battery[1]:
                relay.silent = False
                print(f"in contact again at {t:.0f} s", flush=True)
            if not uploaded and t > 10:
                upload(m, to_items(m_))
                uploaded = True
            if t0 is None:
                if t > a.wait and uploaded:
                    m.set_mode("AUTO")
                    arm(m)
                    # servo 7 releases the bungee: its ground friction is too much for this wing
                    m.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_DO_SET_SERVO, 0, 7, 1900, 0, 0, 0, 0, 0)
                    hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=5)
                    if hb and hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                        t0 = t_volt = t
                        print(f"armed at {t:.0f} s, {len(m_.items)} items, airspeeds {speeds}", flush=True)
                continue
            if a.flight == "glides" and 3 < seq < last:
                want = msg.relative_alt > 60e3 and (t - t0) > 120 and (t % CYCLE) < GLIDE
                if want != cut:
                    set_param(m, "THR_MAX", 0 if want else THR_MAX)
                    set_param(m, "TECS_SPDWEIGHT", 2.0 if want else 1.0)  # the airspeed on the elevator in a glide
                    cut = want
            at = a.reboot or (a.swap_battery or (None,))[0]
            if at and t > at and not rebooted:
                relay.silent = bool(a.swap_battery)
                print(f"{'battery changed' if a.swap_battery else 'rebooting'} at {soc:.0%}", flush=True)
                sitl.kill()
                sitl.wait()
                m.close()
                a.start += int(t)  # the time of day goes on
                sitl, m = boot(False)
                rebooted = True
                relay.clock = t_print = 0.0
                if a.swap_battery:
                    t0, t_last, used, start, soc, a.wait = None, None, 0.0, 1.0, 1.0, a.swap_battery[1] + 45
                    set_param(m, "SIM_BATT_VOLTAGE", float(ac.battery.voltage(1.0, 0.0)))
                else:
                    t0 = 0.0
                    a.minutes = min(a.minutes, 3)
                continue
            if seq == last and done is None:
                done = t
            if (done is not None and t - done > 60) or t - t0 > a.minutes * 60:
                print(f"ended at {t:.0f} s on item {seq} of {last}, state of charge {soc:.0%}", flush=True)
                break
        arm(m, force_disarm=True)
        time.sleep(3)
    finally:
        relay.stop.set()
        m.close()
        sitl.kill()  # it can wait for its TCP client for ever if only asked to end
        sitl.wait(10)
    logs = sorted((run / "logs").glob("*.BIN"), key=lambda p: p.stat().st_mtime)
    if not logs:
        raise RuntimeError(f"SITL left no log in {run}")
    dest = OUT / f"{a.name or a.flight}.bin"
    shutil.copy(logs[-1], dest)
    shutil.rmtree(run)
    print(f"log: {dest} ({dest.stat().st_size / 1e6:.0f} MB)")
    return dest


def main():
    span = lambda s: tuple(float(v) for v in s.split(":"))  # noqa: E731
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("flight", choices=["powered", "glides"])
    ap.add_argument("--aircraft", type=Path, default=AIRCRAFT)
    ap.add_argument("--speedup", type=float, default=1)
    ap.add_argument("--minutes", type=float, default=60, help="stop this long after arming at the latest")
    ap.add_argument("--out", default="127.0.0.1:14555", help="where the telemetry goes")
    ap.add_argument("--name", help="of the .bin kept in local/sitl")
    ap.add_argument("--wait", type=float, default=40, help="seconds after boot before arming")
    ap.add_argument("--start", type=int, default=1799146800, help="UNIX time of the flight (2027-01-05 11:00 UTC)")
    ap.add_argument("--drop", type=span, action="append", default=[], metavar="AT:SECONDS")
    ap.add_argument("--reboot", type=float, metavar="AT")
    ap.add_argument("--swap-battery", type=span, metavar="AT:SECONDS")
    ap.add_argument("--charge", type=float, default=1.0)
    ap.add_argument("--no-solar-monitor", action="store_true")
    ap.add_argument("--swap-monitors", action="store_true")
    ap.add_argument("--instance", type=int, default=0, help="of SITL, to fly several at once")
    ap.add_argument("--defaults", type=Path, default=ARDUPILOT / "Tools" / "autotest" / "models" / "plane.parm")
    fly(ap.parse_args())


if __name__ == "__main__":
    main()
