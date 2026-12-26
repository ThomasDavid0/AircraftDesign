"""Where the live tool's telemetry comes from: a MAVLink stream, or a log
replayed through the same path.

Every source keeps a `flightdata.flight.mavlink.MavlinkRecord` (under `lock`)
that grows as messages arrive, and gives it as a `flightdata.Flight`, which
goes through `flight_state` as a log does:

- `listen(device)`: MAVLink over UDP, from Mission Planner's MAVLink mirror,
  SITL or MAVProxy (`MavlinkListener`). It only listens.
- `Replay.from_tlog(path)`: a Mission Planner .tlog, its messages fed into the
  record at their recorded times, `speed` times faster than real time.
- `Replay.from_bin(path)`: a DataFlash .bin log turned into the telemetry
  ArduPilot would have sent at Mission Planner's usual rates (`TELEMETRY_RATES`:
  the attitude and VFR_HUD at 4 Hz, the rest at 2 Hz and the heartbeat at 1 Hz),
  so a logged flight exercises the live path with what telemetry carries
  (plan decision 2): the attitude, position and EKF velocity, the airspeed
  estimate and throttle, static pressure, the wind, each battery monitor, the
  flight mode and mission item, the GPS time, the parameters and the mission.

A replay can also send its messages to a UDP address (`udp_out`), to test the
listener and the dashboard as if a ground station were mirroring them.
"""

from __future__ import annotations

import socket
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pandas as pd
from loguru import logger

# Telemetry fields added to the Flight, as flight_state reads them (the same
# columns a .bin log's Flight gets from CTUN, AOA and MISE)
TELEMETRY_COLUMNS = {
    "VFR_HUD": {"ctun_throttle": "throttle"},  # %
    "MISSION_CURRENT": {"mission_item": "seq"},
    "AOA_SSA": {"aoa_aoa": "AOA", "aoa_ssa": "SSA"},  # degrees
}
TELEMETRY_RATES = {  # Hz, about what Mission Planner asks for
    "ATTITUDE": 4.0,
    "VFR_HUD": 4.0,
    "GLOBAL_POSITION_INT": 2.0,
    "GPS_RAW_INT": 2.0,
    "SCALED_PRESSURE": 2.0,
    "WIND": 2.0,
    "BATTERY_STATUS": 2.0,
    "SYSTEM_TIME": 2.0,
    "MISSION_CURRENT": 2.0,
    "RAW_IMU": 2.0,
    "HEARTBEAT": 1.0,
}


def _mavlink():
    try:
        from flightdata.flight.mavlink import MavlinkListener, MavlinkRecord
        from pymavlink.dialects.v20 import ardupilotmega as mavlink
    except ImportError as e:  # pragma: no cover
        raise ImportError("the live tool needs flightdata and pymavlink: install acdesign[live]") from e
    return mavlink, MavlinkRecord, MavlinkListener


def _tlog_messages(path: str | Path):
    """The messages of a .tlog, each with its arrival time in _timestamp."""
    from pymavlink import mavutil

    mlog = mavutil.mavlink_connection(str(path), notimestamps=False, robust_parsing=True)
    try:
        while (m := mlog.recv_msg()) is not None:
            if m.get_type() != "BAD_DATA":
                yield m
    finally:
        mlog.close()  # Windows does not let an open file be moved or deleted


RESUME_WITHIN = 2 * 3600.0  # s since its last message for a .tlog to be of the flight still going on
CLOCK_SLACK = 10.0  # s the vehicle's clock may move against this computer's within one power-up


class _PowerUps:
    """Tells when the vehicle was switched off and on between two messages. Its
    clock then starts again, which shows as a time going back or, when it was out
    of contact for longer than it had been on before, as a clock that runs from
    a later moment. (A step of this computer's clock moves that moment too, but
    without a gap in the vehicle's times.)"""

    def __init__(self):
        self.boot = self.moment = None

    def new(self, boot: float, arrival: float) -> bool:
        """Whether the message sent at `boot` (s, the vehicle's clock) is the first of another power-up."""
        last, self.boot = self.boot, boot
        before, self.moment = self.moment, arrival - boot
        if last is None:
            return False
        return boot < last - 5.0 or (boot > last + 2.0 and self.moment - before > CLOCK_SLACK)


def _live_record():
    """A MavlinkRecord that starts again whenever the vehicle does (the
    library's own sees only a clock that goes back)."""
    _, MavlinkRecord, _ = _mavlink()

    class LiveRecord(MavlinkRecord):
        def add(self, msg, arrival=None) -> bool:
            boot = getattr(msg, "time_boot_ms", None)
            if boot is not None and arrival is not None and msg.get_type() in self.tables and self._vehicle(msg):
                if self.power_ups.new(boot / 1e3, arrival) and len(self):
                    logger.warning("the vehicle was switched off and on: the telemetry record starts again")
                    self.reset()
            return super().add(msg, arrival)

    rec = LiveRecord(TELEMETRY_COLUMNS)
    rec.power_ups = _PowerUps()
    return rec


def _resumed_record(tlog: Path):
    """The record in a .tlog, to go on with. If the telemetry that arrives is
    from another power-up of the vehicle, the record starts again."""
    rec = _live_record()
    for m in _tlog_messages(tlog):
        rec.add(m, float(m._timestamp))
    if time.time() - rec.last_arrival > RESUME_WITHIN:
        logger.info(f"{tlog.name} is from an earlier flight: starting a new record, and adding to the file")
        return _live_record()
    logger.info(f"{tlog.name} already has telemetry: going on from it, unless the vehicle was switched off since")
    return rec


def tlog_records(path: str | Path) -> list:
    """The telemetry of a .tlog as a MavlinkRecord for each time the vehicle was
    switched on: a ground station left running through a battery change records
    several flights in one file, each on a clock from zero."""
    _, MavlinkRecord, _ = _mavlink()
    recs, power_ups = [MavlinkRecord(TELEMETRY_COLUMNS)], _PowerUps()
    for m in _tlog_messages(path):
        rec, boot = recs[-1], getattr(m, "time_boot_ms", None)
        if boot is not None and m.get_srcSystem() == rec.sysid and m.get_type() in rec.tables and power_ups.new(boot / 1e3, float(m._timestamp)):
            rec = MavlinkRecord(TELEMETRY_COLUMNS, sysid=rec.sysid, mission_items=dict(rec.mission_items),
                                mission_count=rec.mission_count, home=rec.home, ekf_origin=rec.ekf_origin)  # fmt: skip
            recs.append(rec)
        rec.add(m, float(m._timestamp))
    return recs


def listen(device: str = "udpin:0.0.0.0:14550", tlog: str | Path | None = None):
    """A started listener on a MAVLink stream (see flightdata's MavlinkListener).
    With `tlog`, what arrives is also recorded there; if it has this flight's
    telemetry already (the tool or the laptop was restarted), the record goes on
    from it, with the battery counted from the start of the flight."""
    _, _, MavlinkListener = _mavlink()
    src = MavlinkListener(device, extra=TELEMETRY_COLUMNS, tlog=tlog)
    resume = tlog is not None and Path(tlog).exists() and Path(tlog).stat().st_size
    src.record = _resumed_record(Path(tlog)) if resume else _live_record()
    src.name = device
    src.done = False
    return src.start()


@dataclass
class _Msg:
    arrival: float
    msg: object


class Replay:
    """Messages fed into a MavlinkRecord at their arrival times, `speed` times
    faster than they arrived (None: as fast as possible). `start` (s from the
    first message) feeds everything before it at once."""

    def __init__(self, messages: list[_Msg], speed: float | None = 10.0, name: str = "replay",
                 udp_out: str | None = None, start: float = 0.0):  # fmt: skip
        _, MavlinkRecord, _ = _mavlink()
        self.messages = sorted(messages, key=lambda m: m.arrival)
        self.speed = speed
        self.name = name
        self.record = MavlinkRecord(TELEMETRY_COLUMNS)
        self.lock = threading.Lock()
        self.start_offset = start
        self.udp = None
        if udp_out:
            host, port = udp_out.rsplit(":", 1)
            self.udp = (socket.socket(socket.AF_INET, socket.SOCK_DGRAM), (host, int(port)))
        self.i = 0
        self.done = False
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    # --- sources ---

    @staticmethod
    def from_tlog(path: str | Path, **kwargs) -> Replay:
        msgs = [_Msg(float(m._timestamp), m) for m in _tlog_messages(path)]
        return Replay(msgs, name=Path(path).name, **kwargs)

    @staticmethod
    def from_bin(path: str | Path, rates: dict[str, float] = TELEMETRY_RATES, log=None, **kwargs) -> Replay:
        """A .bin log as the telemetry it would have given (see bin_telemetry)."""
        from acdesign.flightlog import FlightLog

        log = FlightLog.read(path) if log is None else log
        return Replay(bin_telemetry(log, rates), name=Path(path).name, **kwargs)

    # --- feeding ---

    @property
    def t0(self) -> float:
        return self.messages[0].arrival if self.messages else 0.0

    def _feed(self, m: _Msg):
        with self.lock:
            self.record.add(m.msg, m.arrival)
        if self.udp is not None:
            self.udp[0].sendto(bytes(m.msg.get_msgbuf()), self.udp[1])

    def feed_until(self, arrival: float):
        """Feed every message up to `arrival` (s, the replayed clock)."""
        while self.i < len(self.messages) and self.messages[self.i].arrival <= arrival:
            self._feed(self.messages[self.i])
            self.i += 1
        if self.i >= len(self.messages):
            self.done = True

    def run_all(self) -> Replay:
        self.feed_until(np.inf)
        return self

    def _run(self):
        self.feed_until(self.t0 + self.start_offset)
        wall0, clock0 = time.monotonic(), self.t0 + self.start_offset
        while not self._stop.is_set() and not self.done:
            if self.speed is None:
                self.feed_until(np.inf)
                break
            clock = clock0 + (time.monotonic() - wall0) * self.speed
            self.feed_until(clock)
            if not self.done:
                nxt = self.messages[self.i].arrival
                time.sleep(min(max((nxt - clock) / self.speed, 0.0), 0.05))
        logger.info(f"{self.name}: replay finished ({len(self.messages)} messages)")

    def start(self) -> Replay:
        self._thread = threading.Thread(target=self._run, name=f"replay {self.name}", daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(2.0)

    def flight(self, **kwargs):
        with self.lock:
            return self.record.flight(**kwargs)

    @property
    def clock(self) -> float:
        """Seconds of the recording replayed so far."""
        return self.messages[max(self.i - 1, 0)].arrival - self.t0 if self.messages else 0.0

    @property
    def duration(self) -> float:
        return self.messages[-1].arrival - self.t0 if self.messages else 0.0


# --- a .bin log as telemetry -------------------------------------------------------------


def _sampled(d: pd.DataFrame, col: str, t: np.ndarray, step: bool = False) -> np.ndarray:
    if col not in d or d[col].isna().all():
        return np.full(len(t), np.nan)
    ok = d[col].notna().to_numpy()
    src, y = d.time_flight.to_numpy(float)[ok], d[col].to_numpy(float)[ok]
    if step:
        i = np.searchsorted(src, t, side="right") - 1
        return np.where(i >= 0, y[np.clip(i, 0, None)], np.nan)
    return np.interp(t, src, y, left=np.nan, right=np.nan)


def _int(v, nan: int = 0) -> int:
    return nan if not np.isfinite(v) else int(round(v))


def bin_telemetry(log, rates: dict[str, float] = TELEMETRY_RATES, latency: float = 0.05) -> list[_Msg]:
    """The telemetry an ArduPilot vehicle would have sent during a FlightLog, as
    pymavlink messages with their arrival times: each type sampled from the
    log's Flight at its rate (`rates`, Hz), the parameters and the mission sent
    first (as a ground station downloads them on connecting). Arrival is the
    UTC time (s since the epoch) when the log has GPS time, plus `latency`."""
    from acdesign.mission.replay import log_utc

    mavlink, _, _ = _mavlink()
    mav = mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
    fl = log.flight()
    d = fl.data.reset_index(drop=True).sort_values("time_flight")
    tf = d.time_flight.to_numpy(float)
    try:
        utc0 = log_utc(log).timestamp()
    except (ValueError, KeyError):
        utc0 = None
    base = (utc0 or 0.0) + latency
    out: list[_Msg] = []

    def times(typ):
        r = rates.get(typ)
        if not r:
            return np.empty(0)
        return np.arange(np.ceil(tf[0] * r) / r, tf[-1], 1 / r)

    def emit(t, msg):
        msg.pack(mav)
        out.append(_Msg(base + float(t), msg))

    t_first = tf[0]
    first_mode = _sampled(d, "flightmode_b", np.array([t_first]), step=True)[0]
    emit(t_first - 0.01, mavlink.MAVLink_heartbeat_message(1, 3, 1, _int(first_mode), 3, 3))
    for i, (name, value) in enumerate(log.params.items()):
        emit(t_first + i * 1e-3, mavlink.MAVLink_param_value_message(name.encode()[:16], float(value), 9,
                                                                       len(log.params), i))  # fmt: skip
    cmd = log.mission
    if len(cmd):
        emit(t_first, mavlink.MAVLink_mission_count_message(255, 190, len(cmd), 0))
        for r in cmd.itertuples():
            emit(t_first, mavlink.MAVLink_mission_item_int_message(
                255, 190, int(r.CNum), int(r.Frame), int(r.CId), 0, 1, float(r.Prm1), float(r.Prm2), float(r.Prm3),
                float(r.Prm4), int(round(r.Lat * 1e7)), int(round(r.Lng * 1e7)), float(r.Alt), 0,
            ))  # fmt: skip

    s = lambda c, t, step=False: _sampled(d, c, t, step)  # noqa: E731
    home_alt = float(np.nanmin(d.pos_altitude)) if "pos_altitude" in d else 0.0
    t = times("ATTITUDE")
    att = [s(f"attitude_{a}", t) for a in ("roll", "pitch", "yaw")]
    rate = [s(f"axisrate_{a}", t) for a in ("roll", "pitch", "yaw")]
    for k in range(len(t)):
        if np.isfinite(att[0][k]):
            emit(t[k], mavlink.MAVLink_attitude_message(int(t[k] * 1e3), att[0][k], att[1][k],
                 float(np.mod(att[2][k] + np.pi, 2 * np.pi) - np.pi), *(np.nan_to_num(r[k]) for r in rate)))  # fmt: skip
    t = times("GLOBAL_POSITION_INT")
    lat, lon, alt = (s(f"pos_{c}", t) for c in ("latitude", "longitude", "altitude"))
    vn, ve, vd = (s(f"velocity_{c}", t) for c in "NED")
    yaw = s("attitude_yaw", t)
    for k in range(len(t)):
        if np.isfinite(lat[k]):
            emit(t[k], mavlink.MAVLink_global_position_int_message(
                int(t[k] * 1e3), _int(lat[k] * 1e7), _int(lon[k] * 1e7), _int(alt[k] * 1e3),
                _int((alt[k] - home_alt) * 1e3), _int(vn[k] * 100), _int(ve[k] * 100), _int(vd[k] * 100),
                _int(np.degrees(np.mod(yaw[k], 2 * np.pi)) * 100, 65535),
            ))  # fmt: skip
    t = times("GPS_RAW_INT")
    glat, glon, galt = (s(f"gps_{c}", t) for c in ("latitude", "longitude", "altitude"))
    sats, hdop = s("gps_satellites", t), s("gps_hdop", t)
    for k in range(len(t)):
        if np.isfinite(glat[k]):
            emit(t[k], mavlink.MAVLink_gps_raw_int_message(
                int(((utc0 or 0) + t[k]) * 1e6), 3, _int(glat[k] * 1e7), _int(glon[k] * 1e7), _int(galt[k] * 1e3),
                _int(hdop[k] * 100, 65535), 65535, 0, 65535, _int(sats[k], 255),
            ))  # fmt: skip
    t = times("VFR_HUD")
    aspd = s("air_speed", t) if "air_speed" in d else s("ctun_airspeed", t)
    thr = s("ctun_throttle", t)
    vn, ve, vd = (s(f"velocity_{c}", t) for c in "NED")
    alt, yaw = s("pos_altitude", t), s("attitude_yaw", t)
    for k in range(len(t)):
        if np.isfinite(aspd[k]):
            emit(t[k], mavlink.MAVLink_vfr_hud_message(
                float(aspd[k]), float(np.hypot(vn[k], ve[k])), _int(np.degrees(np.mod(yaw[k], 2 * np.pi))),
                _int(thr[k]), float(alt[k]), float(-vd[k]),
            ))  # fmt: skip
    t = times("SCALED_PRESSURE")
    p, temp = s("air_pressure", t), s("air_temperature", t)
    for k in range(len(t)):
        if np.isfinite(p[k]):
            emit(t[k], mavlink.MAVLink_scaled_pressure_message(int(t[k] * 1e3), p[k] / 100, 0.0, _int(temp[k] * 100)))
    t = times("WIND")
    wn, we = s("wind_N", t), s("wind_E", t)
    for k in range(len(t)):
        if np.isfinite(wn[k]):
            direction = np.mod(np.degrees(np.arctan2(-we[k], -wn[k])), 360)
            emit(t[k], mavlink.MAVLink_wind_message(float(direction), float(np.hypot(wn[k], we[k])), 0.0))
    t = times("BATTERY_STATUS")
    for i in range(10):
        sfx = "" if i == 0 else f"_{i}"
        if f"battery_voltage{sfx}" not in d:
            continue
        v, c = s(f"battery_voltage{sfx}", t), s(f"battery_current{sfx}", t)
        ah, wh = s(f"battery_totalcurrent{sfx}", t), s(f"battery_totalenergy{sfx}", t)
        for k in range(len(t)):
            if not np.isfinite(v[k]):
                continue
            mv, cells = v[k] * 1000, []
            for _ in range(10):  # the pack voltage over as many cells as it needs, as ArduPilot sends it
                cells.append(int(min(max(mv, 0), 65534)) if mv > 0 or not cells else 65535)
                mv -= 65534
            emit(t[k] + 1e-4 * i, mavlink.MAVLink_battery_status_message(
                i, 0, 0, 32767, cells, _int(c[k] * 100, -1), _int(ah[k] * 1000, -1), _int(wh[k] * 36, -1), -1,
            ))  # fmt: skip
    if utc0 is not None:
        for tk in times("SYSTEM_TIME"):
            emit(tk, mavlink.MAVLink_system_time_message(int((utc0 + tk) * 1e6), int(tk * 1e3)))
    t = times("HEARTBEAT")
    mode = s("flightmode_b", t, step=True)
    for k in range(len(t)):
        emit(t[k], mavlink.MAVLink_heartbeat_message(1, 3, 1 | 128, _int(mode[k]), 4, 3))
    t = times("MISSION_CURRENT")
    item = s("mission_item", t, step=True)
    for k in range(len(t)):
        if np.isfinite(item[k]):
            emit(t[k], mavlink.MAVLink_mission_current_message(_int(item[k])))
    t = times("RAW_IMU")
    acc = [s(f"acceleration_{a}", t) for a in "xyz"]
    for k in range(len(t)):
        if np.isfinite(acc[0][k]):
            mg = [_int(a[k] / 9.80665 * 1000) for a in acc]
            emit(t[k], mavlink.MAVLink_raw_imu_message(int(t[k] * 1e6), *mg, 0, 0, 0, 0, 0, 0))
    return out
