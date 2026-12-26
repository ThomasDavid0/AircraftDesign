"""The live tool's estimates from the flight so far.

`LiveMonitor` takes a source (sources.py) and, every `update_every` seconds,
puts its growing `Flight` through `flight_state` (as a log is) and works out:

- the state estimate (`estimate`): position from home, height, airspeed (the
  logged EAS and true), ground speed, ArduPilot's wind, load and solar power,
  energy used and the battery's state of charge (the charge counted from the
  start as the simulator's battery counts it, and from the voltage corrected
  for the current, with an alarm when the voltage reads well below the count:
  a pack with less in it than the aircraft file says), the flight mode and the mission
  item;
- the airspeed calibration on the flight so far (`calibration`, plan decision
  10): the wind-triangle scale and its warnings, once the aircraft has flown
  enough headings;
- drag and propulsion against the model in 10 s bins (bins.py): the drag
  coefficient (measured in glides, apparent when powered) and the overall
  propulsion efficiency, each against the model's ends at the bin's
  condition;
- the model against the measurement (`residual`, decision 1): the measured
  load power over the model's likely at the same condition (airspeed,
  density, bank, climb), over the last minute, the last five minutes and the
  whole flight, against the model's low-high band, with an alarm when the
  five-minute ratio stays outside the band; and the solar power over the
  clear-sky model;
- every `predict_every` seconds in its own thread, the forward prediction
  (predict.py): the simulator from the current state over the rest of the
  mission, at most `horizon` seconds ahead. Without a forecast, in
  ArduPilot's wind of the last ten minutes and with the sun cut by the
  measured over clear-sky solar power of the last five minutes, both held.
  With a forecast (mission.forecast; a `Forecast`, a cached file, or "auto":
  fetched or taken from the cache for the home site and the flight's time),
  the forecast's wind, air and cloud ahead, with ArduPilot's wind and the
  measured solar fraction now, the difference fading over `wind_tau` and
  `cloud_tau` seconds ahead (forecast.blend_wind, blend_cloud). The residual
  itself stays against the clear sky. ArduPilot sends a wind of exactly zero
  while it has no estimate, so that counts as no wind (`wind_measured`);
  without one, the prediction is in the forecast's wind, or calm air, and it
  carries a warning.

`latest` is the newest of each, replaced whole (so other threads can read it).
Nothing is sent to the aircraft.
"""

from __future__ import annotations

import copy
import threading
import time
import traceback
from dataclasses import dataclass, field, replace
from pathlib import Path

import geometry as g
import numpy as np
import pandas as pd
from loguru import logger

from acdesign.flightlog import LogSetup, flight_state
from acdesign.flightlog.calibration import AirspeedCalibration, AirspeedLimits, check_log
from acdesign.flightlog.state import MAX_GAP, estimate_airspeed_scale, known_samples, located_samples, missing_monitors, monitor_name
from acdesign.mission.battery import LI_ION, LIPO, Battery
from acdesign.mission.environment import MissionEnvironment, Site, WindProfile
from acdesign.mission.forecast import blend_cloud, blend_wind
from acdesign.mission.replay import airborne, monitor_faults, replay
from acdesign.mission.simulator import SimSettings
from acdesign.mission.waypoints import Mission, MissionItem, read_waypoints
from acdesign.performance.model import ENDS, PerformanceModel

from .bins import performance_bins
from .predict import Prediction, forward_prediction

AIRSPEED_LIMITS = AirspeedLimits()
SOC_GAP = 0.15  # the voltage's state of charge this far below the count is an alarm
LINK_GAP = 10.0  # s without telemetry before it is an alarm
RESTART_SHOWN = 120.0  # s the page says that the autopilot restarted
MONITOR_WAIT = 10.0  # s of telemetry before a battery monitor without data counts as missing
FLIGHT_MODES = {0: "MANUAL", 1: "CIRCLE", 2: "STABILIZE", 3: "TRAINING", 4: "ACRO", 5: "FBWA", 6: "FBWB",
                7: "CRUISE", 8: "AUTOTUNE", 10: "AUTO", 11: "RTL", 12: "LOITER", 13: "TAKEOFF", 15: "GUIDED",
                17: "QSTABILIZE", 18: "QHOVER", 19: "QLOITER", 20: "QLAND", 21: "QRTL", 24: "THERMAL"}  # fmt: skip


@dataclass
class Aircraft:
    """What the live tool knows of the aircraft: its performance model, battery,
    how its log is read (battery monitors, airspeed scale) and its mission."""

    model: PerformanceModel
    battery: Battery
    setup: LogSetup = LogSetup()
    mission: Mission | None = None
    params: dict = field(default_factory=dict)  # override or stand in for the vehicle's
    mass: float | None = None
    scripts: dict = field(default_factory=dict)  # NAV_SCRIPT_TIME command -> Pattern describer (waypoints.py)
    props: tuple[int, float] | None = None  # number of props and their diameter (m), to fit the propulsion (flighttest)
    unconfirmed: list[str] = field(default_factory=list)  # what in the model or the file is still a placeholder

    @staticmethod
    def from_json(path: str | Path) -> Aircraft:
        """An aircraft file: {"model": path, "battery": {"cells", "capacity" (Ah),
        "resistance" (ohm), "chemistry" ("lipo", "li-ion" or "flat"), "voltage"
        (V per cell, for flat), "reserve"}, "propulsion_batteries": [0],
        "solar_batteries": [], "airspeed_scale": 1.0,
        "temperature_offset": 0.0 (K from the ISA), "waypoints": path,
        "params": {...}, "mass": kg, "scripts": {"1": "circles"}, "props": {"n",
        "diameter" (m)}, "unconfirmed": ["mass", ...]}. scripts: NAV_SCRIPT_TIME
        commands and the describer of each (waypoints.SCRIPTS). props: for
        fitting the propulsion to logs. unconfirmed: what is still a
        placeholder, which the tools say. Paths are relative to the file."""
        import json

        path = Path(path)
        c = json.loads(path.read_text(encoding="utf-8"))
        rel = lambda p: p if Path(p).is_absolute() else path.parent / p  # noqa: E731
        model = PerformanceModel.load(rel(c["model"]))
        b = dict(c.get("battery", {}))
        chem = b.pop("chemistry", "lipo").lower()
        v_cell = b.pop("voltage", 4.2)
        ocv = {"lipo": LIPO, "li-ion": LI_ION, "liion": LI_ION}.get(chem)
        if chem == "flat":
            ocv = (np.array([0.0, 1.0]), np.array([v_cell, v_cell]))
        battery = Battery(ocv=ocv, **b)
        setup = LogSetup(tuple(c.get("propulsion_batteries", [0])), tuple(c.get("solar_batteries", [])),
                         float(c.get("airspeed_scale", 1.0)), float(c.get("temperature_offset", 0.0)))  # fmt: skip
        mission = read_waypoints(rel(c["waypoints"])) if c.get("waypoints") else None
        from acdesign.mission.waypoints import SCRIPTS

        scripts = {int(k): SCRIPTS[v] for k, v in c.get("scripts", {}).items()}
        props = (int(c["props"]["n"]), float(c["props"]["diameter"])) if c.get("props") else None
        return Aircraft(model, battery, setup, mission, c.get("params", {}), c.get("mass"), scripts, props,
                        list(c.get("unconfirmed", [])))  # fmt: skip


def _placed(p: g.GPS) -> bool:
    """Whether a position is one: an autopilot without a GPS fix gives zeros."""
    return bool(abs(p.lat[0]) > 0.01 or abs(p.long[0]) > 0.01)


def _home(mission: Mission | None, record, flight) -> g.GPS:
    """The mission's home, the vehicle's, or the lowest position so far; 0, 0, 0 while there is none."""
    if mission is not None and _placed(mission.home):
        return mission.home
    if record is not None and record.home is not None:
        return g.GPS(*record.home)
    d = flight.data[located_samples(flight.data)].dropna(subset=["pos_latitude"])
    i = d.pos_altitude.idxmin() if len(d) else None
    return g.GPS(d.pos_latitude[i], d.pos_longitude[i], d.pos_altitude[i]) if i is not None else g.GPS(0, 0, 0)


def mission_from_record(record) -> Mission | None:
    """The mission seen in the telemetry (complete downloads only)."""
    if record is None or not record.mission_complete:
        return None
    m = record.mission
    items = [MissionItem(int(r.seq), int(r.command), int(r.frame), (r.param1, r.param2, r.param3, r.param4),
                         float(r.lat), float(r.lon), float(r.alt)) for r in m.itertuples()]  # fmt: skip
    home = items[0]
    return Mission(g.GPS(home.lat, home.lon, home.alt), items, "vehicle")


def initial_soc(state: pd.DataFrame, battery: Battery, net_current: np.ndarray, max_current: float = 3.0,
                within: float = 60.0) -> float:  # fmt: skip
    """The state of charge at the start of the record, from the voltage
    corrected for the current: over the first ten seconds of samples at low
    current in the first `within` seconds, or, when there are none (the tool
    started in flight), over the first ten seconds whatever the current. Full,
    with a warning, when the voltage can't say (none, or a flat curve)."""
    if battery.ocv[1][-1] <= battery.ocv[1][0]:
        logger.warning("the battery's voltage curve is flat: taken as full at the start of the record")
        return 1.0
    known = np.isfinite(state.voltage.to_numpy()) & np.isfinite(net_current)
    ok = known & (np.abs(net_current) < max_current) & (state.t - state.t.iloc[0] < within).to_numpy()
    if not ok.any():
        ok = known
        if not ok.any():
            logger.warning("no battery voltage: taken as full at the start of the record")
            return 1.0
        logger.warning("the record starts under load: the state of charge is from the voltage corrected for the "
                       "current, and is less certain than from a rested battery")  # fmt: skip
    i = np.flatnonzero(ok)[:50]
    v = state.voltage.to_numpy()[i] + net_current[i] * battery.resistance
    return float(np.clip(battery.soc_from_voltage(np.median(v)), 0, 1))


def energy_drawn(state: pd.DataFrame) -> np.ndarray:
    """The load energy (Wh) since the start of the record. The battery monitors
    count from the autopilot's boot, which is earlier when the tool is started
    in flight; the state of charge at the start is from the voltage then."""
    e = state.energy_used.to_numpy(float)
    known = np.flatnonzero(np.isfinite(e))
    return e - e[known[0]] if len(known) else e


def soc_counted(state: pd.DataFrame, battery: Battery, soc0: float) -> np.ndarray:
    """The state of charge along the state, counted from soc0 as Battery.step
    does: by charge, so the loss in the pack's resistance is in it, with
    charge_efficiency on what goes in and nothing stored above full. The load is
    the monitors' energy count over the voltage, which a gap in the telemetry
    does not lose; the solar power is integrated from the samples."""
    volts = state.voltage.ffill().bfill().to_numpy(float)
    if not np.isfinite(volts).all():
        volts = np.where(np.isfinite(volts), volts, battery.open_circuit(soc0))
    load = np.diff(np.nan_to_num(energy_drawn(state)), prepend=0.0)  # Wh in each sample
    dt = np.diff(state.t.to_numpy(float), prepend=float(state.t.iloc[0]))
    ah = (load - np.nan_to_num(state.power_solar.to_numpy(float)) * dt / 3600) / np.maximum(volts, 1.0)
    ah = np.where(ah < 0, ah * battery.charge_efficiency, ah)
    soc = soc0 - np.cumsum(ah) / battery.capacity
    soc = soc - np.maximum(np.maximum.accumulate(soc) - 1.0, 0.0)  # what a full pack could not take
    return np.clip(soc, 0.0, 1.0)


def soc_disagreement(est: dict, battery: Battery) -> str:
    """The alarm when the voltage says there is well less in the pack than the
    count; empty when it does not, or the voltage can't say (a flat curve)."""
    count, volts = est["soc_count"], est["soc_voltage"]
    if battery.ocv[1][-1] <= battery.ocv[1][0] or not np.isfinite(volts) or count - volts <= SOC_GAP:
        return ""
    return (f"battery voltage says {volts:.0%}, the charge count {count:.0%}: the pack may hold less than its {battery.capacity:g} Ah "
            "(cold, worn, or not full at the start), so the prediction is too hopeful")  # fmt: skip


def sparse_telemetry(state: pd.DataFrame, flying: np.ndarray, window: float = 300.0, min_time: float = 60.0) -> str:
    """The alarm when most of the last `window` seconds of flight is gaps between
    samples, which everything that compares with the model leaves out."""
    recent = flying & (state.t > state.t.iloc[-1] - window).to_numpy()
    lost = ~known_samples(state)[recent]
    if lost.sum() * float(np.median(np.diff(state.t))) < min_time or lost.mean() <= 0.5:
        return ""
    return (f"{lost.mean():.0%} of the last {window / 60:.0f} min is missing from the telemetry (over {MAX_GAP:g} s between messages), so the "
            "aircraft is hardly being checked against the model: check the link and the ground station's telemetry rates")  # fmt: skip


def wind_measured(state: pd.DataFrame) -> np.ndarray:
    """Where the state has a wind estimate. ArduPilot sends WIND whether or not
    its estimate is valid, exactly zero until the EKF starts on one."""
    if "wind_e" not in state or "wind_n" not in state:
        return np.zeros(len(state), bool)
    e, n = state.wind_e.to_numpy(float), state.wind_n.to_numpy(float)
    return np.isfinite(e) & np.isfinite(n) & ((e != 0) | (n != 0))


def estimate(state: pd.DataFrame, battery: Battery, home: g.GPS, soc0: float, solar_wh: float, soc: float,
             flying: bool | None = None) -> dict:  # fmt: skip
    """The latest state of the aircraft (see the module docstring), soc its
    counted state of charge; the wind is
    NaN when there is no estimate of it now."""
    last = state.iloc[-1]
    d = g.GPS(last.lat, last.lon, last.alt) - home if np.isfinite(last.lat) else g.Point(np.nan, np.nan, np.nan)
    windy = wind_measured(state.iloc[-1:])[0]
    wind_e, wind_n = (float(last.wind_e), float(last.wind_n)) if windy else (np.nan, np.nan)
    used = float(energy_drawn(state)[-1])  # load, from the propulsion battery monitors
    net = used - solar_wh
    tail = state.iloc[-50:]  # 10 s at 5 Hz
    i_net = ((tail.power_prop - tail.power_solar) / tail.voltage).median()
    v_rest = float(tail.voltage.median() + i_net * battery.resistance)
    return dict(
        t=float(last.t), lat=float(last.lat), lon=float(last.lon), alt=float(last.alt),
        height=float(last.alt - home.alt[0]), x=float(d.y[0]), y=float(d.x[0]),
        distance=float(np.hypot(d.x[0], d.y[0])), eas=float(last.eas / last.airspeed_scale), tas=float(last.tas),
        ground_speed=float(np.hypot(last.vn, last.ve)), climb=float(last.vz), roll=float(last.roll),
        heading=float(np.degrees(last.yaw) % 360), course=float(np.degrees(np.arctan2(last.ve, last.vn)) % 360),
        wind_e=wind_e, wind_n=wind_n, wind_speed=float(np.hypot(wind_e, wind_n)),
        wind_from=float(np.degrees(np.arctan2(-wind_e, -wind_n)) % 360), rho=float(last.rho),
        power_load=float(tail.power_prop.mean()), power_solar=float(tail.power_solar.mean()),
        voltage=float(last.voltage), current=float(last.current), energy_load=used, energy_solar=solar_wh,
        energy_net=net, soc0=soc0, soc_count=float(soc),
        soc_voltage=float(np.clip(battery.soc_from_voltage(v_rest), 0, 1)),
        mode=FLIGHT_MODES.get(int(last.get("mode", -1)), str(int(last.get("mode", -1)))) if np.isfinite(
            last.get("mode", np.nan)) else "?",
        mode_number=int(last.get("mode", -1)) if np.isfinite(last.get("mode", np.nan)) else -1,
        mission_item=int(last.mission_item) if np.isfinite(last.get("mission_item", np.nan)) else -1,
        airborne=bool(airborne(state)[-1]) if flying is None else flying,
    )  # fmt: skip


def calibration(state: pd.DataFrame, limits: AirspeedLimits = AIRSPEED_LIMITS, min_time: float = 120.0,
                min_sectors: int = 4, name: str = "this flight") -> dict:  # fmt: skip
    """The airspeed calibration of the flight so far (decision 10): the
    wind-triangle scale relative to the logged airspeed, from straight, flying
    samples, once there are min_time seconds of them spread over min_sectors of
    eight heading sectors."""
    ok = ((state.tas > 8) & (state.roll.abs() < np.radians(20))).to_numpy() & airborne(state) & known_samples(state)
    d = state[ok]
    dt = float(np.median(np.diff(state.t))) if len(state) > 1 else 0.2
    sectors = len(np.unique(np.floor(np.mod(d.yaw, 2 * np.pi) / (np.pi / 4)))) if len(d) else 0
    out = dict(ready=False, seconds=len(d) * dt, sectors=int(sectors), scale=np.nan, rms=np.nan, warnings=[])
    if len(d) * dt < min_time or sectors < min_sectors:
        out["status"] = (f"waiting: {len(d) * dt:.0f} s of straight flight over {sectors} of 8 heading sectors "
                         f"(needs {min_time:.0f} s over {min_sectors})")  # fmt: skip
        return out
    r = estimate_airspeed_scale(d, chunk=300.0)
    applied = float(state.airspeed_scale.iloc[0])
    cal = AirspeedCalibration(name, applied * r["scale"], r["rms"], r["n"])
    w = check_log(cal, limits)
    if abs(r["scale"] - 1) <= limits.applied * 2:  # the scale in use is this flight's: the log's own scale is known
        w = [x for x in w if "airspeed scale" not in x or "rms" in x]
        notes = [f"the logged airspeed reads {cal.scale:.3f} x low; the scale in use ({applied:.3f}) corrects it"] if abs(
            cal.scale - 1) > limits.scale else []  # fmt: skip
    else:
        notes = []
        w.append(f"the scale in use ({applied:.3f}) differs from this flight's estimate ({cal.scale:.3f})")
    out.update(ready=True, scale=cal.scale, applied=applied, rms=cal.rms, warnings=w, notes=notes,
               status="ok" if not w else "warning")  # fmt: skip
    return out


@dataclass(frozen=True)
class ResidualLimits:
    windows: tuple[float, ...] = (60.0, 300.0)  # s
    alarm_window: float = 300.0  # s, the window the alarm is on
    min_time: float = 120.0  # s of airborne samples before it can alarm
    hold: float = 60.0  # s outside the band before the alarm
    tolerance: float = 0.05  # the alarm band is at least 1 -+ this (measurement and unmodelled transients)


def residual(rep: pd.DataFrame, limits: ResidualLimits = ResidualLimits()) -> dict:
    """Measured load over the model's likely, over windows to now and the
    whole flight, with the model's band (low / likely, high / likely) over the
    same samples; the solar measured over modelled; and the alarm: the
    alarm-window ratio outside the band (widened to at least 1 -+ tolerance)
    for `hold` seconds."""
    if len(rep) < 10:
        return dict(ready=False, alarm=False, status="waiting for flight", series=pd.DataFrame())
    dt = float(np.median(np.diff(rep.t)))
    t_end = float(rep.t.iloc[-1])
    # where the model gives no power (outside its range) there is nothing to compare: leave the measurement out too
    known = np.isfinite(rep[["load_low", "load_likely", "load_high"]]).all(axis=1) | rep.power_prop.isna()
    recent_ = known[rep.t > t_end - limits.alarm_window]
    if recent_.mean() < 0.5:
        return dict(ready=False, alarm=True, series=pd.DataFrame(), status="the model gives no power for the conditions "
                    f"flown (outside its range) in {1 - recent_.mean():.0%} of the last {limits.alarm_window / 60:.0f} min: the aircraft "
                    "is not being checked against it")  # fmt: skip
    rep = rep[known].dropna(subset=["power_prop"])
    if len(rep) < 10:
        return dict(ready=False, alarm=False, status="waiting for the battery monitor", series=pd.DataFrame())
    out = dict(ready=True)

    def ratios(d):
        lk = d.load_likely.sum()
        r = dict(ratio=d.power_prop.sum() / lk, low=d.load_low.sum() / lk, high=d.load_high.sum() / lk,
                 seconds=len(d) * dt)  # fmt: skip
        sl = d.solar_likely.sum()
        r["solar_ratio"] = d.power_solar.sum() / sl if sl > 1e-6 * len(d) else np.nan
        return r

    for w in limits.windows:
        out[f"last_{w:.0f}s"] = ratios(rep[rep.t > t_end - w])
    out["flight"] = ratios(rep)
    # rolling alarm-window ratio, for the chart and the alarm
    # by time, not a number of samples, which would reach further back over a dropout
    quarter = max(int(round(limits.alarm_window / dt)) // 4, 1)
    roll = rep[["power_prop", "load_low", "load_likely", "load_high", "power_solar", "solar_likely"]].set_index(
        pd.to_timedelta(rep.t.to_numpy(), unit="s")).rolling(f"{limits.alarm_window}s", min_periods=quarter).sum()  # fmt: skip
    roll.index = rep.index
    series = pd.DataFrame(dict(t=rep.t, ratio=roll.power_prop / roll.load_likely, low=roll.load_low / roll.load_likely,
                               high=roll.load_high / roll.load_likely,
                               solar_ratio=roll.power_solar / roll.solar_likely.where(roll.solar_likely > 0)))  # fmt: skip
    hi = np.maximum(series.high, 1 + limits.tolerance)
    lo = np.minimum(series.low, 1 - limits.tolerance)
    outside = ((series.ratio > hi) | (series.ratio < lo)).to_numpy().copy()
    outside[: int(limits.min_time / dt)] = False
    # how long it has been outside, to now
    run = 0
    for o in outside[::-1]:
        if not o:
            break
        run += 1
    held = float(rep.t.iloc[-1] - rep.t.iloc[-run]) + dt if run else 0.0  # with any dropout in it
    a = series.iloc[-1]  # what the alarm is on, so the words agree with it
    alarm = run * dt >= limits.hold and len(rep) * dt >= limits.min_time
    out.update(alarm=alarm, outside_for=held, series=series)
    if alarm:
        way = "above the model's high end: more drag, a weaker propulsion or more electrical load than modelled" if a[
            "ratio"] > a["high"] else "below the model's low end: less drag or a better propulsion than modelled"
        out["status"] = f"measured power {a['ratio']:.2f} x model for {held:.0f} s, {way}"
    elif not np.isfinite(a["ratio"]):  # just after takeoff or a long dropout
        out["status"] = "waiting for more flight to compare"
    else:
        a_in = a["low"] <= a["ratio"] <= a["high"]
        out["status"] = ("within the model's band" if a_in else "outside the model's band, within the alarm's "
                         f"(1 -+ {limits.tolerance:.0%})") if not outside[-1] else f"outside the alarm band for {held:.0f} s"  # fmt: skip
    return out


class LiveMonitor:
    """The live tool's loop over a source; see the module docstring."""

    def __init__(self, source, aircraft: Aircraft, rate: float = 5.0, update_every: float = 1.0,
                 predict_every: float = 5.0, sim_dt: float = 2.0, residual_limits: ResidualLimits = ResidualLimits(),
                 horizon: float = 2 * 3600.0, forecast=None, forecast_folder=None, wind_tau: float = 3600.0,
                 cloud_tau: float = 1800.0):  # fmt: skip
        self.source, self.ac = source, aircraft
        self.forecast = forecast  # Forecast, a path to a cached one, "auto" or None
        self.forecast_folder, self.wind_tau, self.cloud_tau = forecast_folder, wind_tau, cloud_tau
        self.fc: dict | None = None  # the forecast on the environment's time base
        self.rate, self.update_every, self.predict_every, self.sim_dt = rate, update_every, predict_every, sim_dt
        self.residual_limits = residual_limits
        self.horizon = horizon  # s, the forward prediction stops there
        self.latest: dict = dict(status="waiting for telemetry", estimate=None, prediction=None, calibration=None,
                                 residual=None, state=None, errors=[])  # fmt: skip
        self.env: MissionEnvironment | None = None
        self._t_env0 = 0.0
        self.soc0: float | None = None
        self._restarted = -np.inf  # when the vehicle last rebooted (monotonic clock)
        self._solar_measured = bool(aircraft.setup.solar_batteries)
        self._errors: dict[str, str] = {}  # what is failing now, by the pass that failed
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._cal_t = -np.inf
        self._t_first: float | None = None  # the record's first time
        self._t_last = -np.inf  # the last state's time, to see the autopilot reboot
        self._predict_lock = threading.Lock()
        self._latest_lock = threading.Lock()  # update and predict each replace `latest` from its last value

    # --- pieces ---

    @property
    def record(self):
        return getattr(self.source, "record", None)

    def mission(self) -> Mission | None:
        return self.ac.mission or mission_from_record(self.record)

    def params(self) -> dict:
        rec = self.record
        p = dict(rec.parameter_values) if rec is not None else {}
        return p | self.ac.params

    def _put(self, **items):
        with self._latest_lock:
            self.latest = self.latest | items

    def _restart(self):
        """Forget what belongs to the record so far: after a reboot of the
        autopilot its times start again from zero (MavlinkRecord starts again
        too), and the battery may have been changed."""
        logger.warning("the vehicle's clock started again (a reboot): the battery, sun, forecast and calibration start again")
        self.env, self.fc, self.soc0, self._cal_t = None, None, None, -np.inf
        self._restarted = time.monotonic()
        self._put(estimate=None, prediction=None, calibration=None, residual=None, replay=None, state=None, bins=None,
                  soc_series=None, alarms=[])  # fmt: skip

    def _environment(self, state: pd.DataFrame, home: g.GPS) -> MissionEnvironment | None:
        """One environment from the start of the record for 12 h (the sun is
        tabulated once); its wind is updated before each prediction."""
        if self.env is not None:
            return self.env
        rec = self.record
        if not _placed(home):  # no GPS fix yet: the sun and the forecast would be somewhere else's
            return None
        utc = rec.utc_offset() if rec is not None else None
        if utc is None and "time_actual" in self.flight_.data:
            ta = self.flight_.data.time_actual.dropna()
            utc = float((ta - self.flight_.data.time_flight[ta.index]).median()) if len(ta) else None
        if utc is None:
            return None
        t_env0 = float(state.t.iloc[0])
        start = pd.Timestamp(utc + t_env0, unit="s", tz="UTC")
        site = Site(float(home.lat[0]), float(home.long[0]), float(home.alt[0]), "UTC", "home")
        self._t_env0 = t_env0
        self.env = MissionEnvironment(site, start, 12 * 3600.0, temperature_offset=self.ac.setup.temperature_offset,
                                      solar=self.ac.model.solar is not None)  # fmt: skip
        if self.forecast is not None:
            try:
                self.fc = self._forecast(site, start)
                self._error("forecast", None)
            except Exception as e:  # the prediction goes on without it
                self._error("forecast", e)
        return self.env

    def _forecast(self, site: Site, start: pd.Timestamp) -> dict:
        """The forecast's wind, cloud and air on the environment's time base."""
        from acdesign.mission.forecast import Forecast, get_forecast

        fc = self.forecast
        if isinstance(fc, str | Path) and str(fc) != "auto":
            fc = Forecast.load(fc)
        elif str(fc) == "auto":
            past = start < pd.Timestamp.now(tz="UTC") - pd.Timedelta(days=2)
            # from three days before: clear hours to measure the weather model's clear sky against pvlib's
            # a new one goes two days further, so that fetched the day before it still covers the flight offline
            fc = get_forecast(site, start - pd.Timedelta(days=3), start + pd.Timedelta(hours=13),
                              kind="historical" if past else "forecast", folder=self.forecast_folder,
                              ahead=0.0 if past else 2 * 86400.0)  # fmt: skip
        duration = min(12 * 3600.0, float((fc.times[-1] - start).total_seconds()))
        member = "median" if fc.members > 1 else 0
        out = dict(wind=fc.wind(start, duration, member), cloud=fc.cloud(start, duration, member),
                   air=fc.air(start, duration, member), describe=fc.describe(), duration=duration)  # fmt: skip
        logger.info(f"live prediction with the {out['describe']}")
        return out

    def _setup(self, fl) -> tuple[LogSetup | None, list[str]]:
        """How to read the flight so far, and an alarm when that is without a solar
        monitor the aircraft file names: the rest is still worth having in
        flight. None while the monitors' first messages may be on their way."""
        s = self.ac.setup
        missing = missing_monitors(fl, s.solar_batteries)
        t = fl.data.time_flight
        if (missing or missing_monitors(fl, s.propulsion_batteries)) and t.iloc[-1] - t.iloc[0] < MONITOR_WAIT:
            return None, []
        self._solar_measured = bool(s.solar_batteries) and not missing
        if not missing:
            return s, []
        return replace(s, solar_batteries=tuple(i for i in s.solar_batteries if i not in missing)), [
            f"no data from solar battery monitor {', '.join(map(monitor_name, missing))}: the charge count leaves out what those cells "
            "put in, so it reads low, and the prediction takes the sky as the forecast's or clear"]  # fmt: skip

    def update(self) -> dict:
        """One pass: the flight so far through flight_state, the estimate, the
        calibration (every 30 s) and the residual."""
        try:
            fl = self.source.flight()
        except Exception as e:  # no attitude yet
            self._put(status=f"waiting for telemetry ({e})")
            return self.latest
        self.flight_ = fl
        setup, solar_alarm = self._setup(fl)
        if setup is None:
            self._put(status="waiting for the battery monitors")
            return self.latest
        state = flight_state(fl, setup, rate=self.rate, name=getattr(self.source, "name", "live"))
        if len(state) < 10:
            self._put(status="waiting for telemetry")
            return self.latest
        t_now = float(state.t.iloc[-1])
        # the record starts again when the vehicle does, on a clock that can already be past the old one's
        t_first = float(state.t.iloc[0])
        if t_now < self._t_last - 5.0 or (self._t_first is not None and abs(t_first - self._t_first) > 5.0):
            self._restart()
        self._t_last, self._t_first = t_now, t_first
        home = _home(self.mission(), self.record, fl)
        net_i = ((state.power_prop - state.power_solar) / state.voltage).to_numpy()
        if self.soc0 is None:
            self.soc0 = initial_soc(state, self.ac.battery, net_i)
        env = self._environment(state, home)
        mask = airborne(state)
        measured = (mask & known_samples(state)).sum() > 10
        rep = replay(self.ac.model, state, env, self.ac.mass, t0=self._t_env0, mask=mask) if measured else None
        dt = 1 / self.rate
        solar_wh = float(np.nansum(state.power_solar) * dt / 3600)
        soc = soc_counted(state, self.ac.battery, self.soc0)
        est = estimate(state, self.ac.battery, home, self.soc0, solar_wh, soc[-1], bool(mask[-1]))
        res = residual(rep, self.residual_limits) if rep is not None else dict(ready=False, alarm=False,
                                                                                 status="not flying yet")  # fmt: skip
        cal = self.latest.get("calibration")
        if est["t"] - self._cal_t >= 30.0 or cal is None:
            old = (cal or {}).get("warnings", [])
            cal = calibration(state, name=getattr(self.source, "name", "this flight"))
            self._cal_t = est["t"]
            if [w.split(":")[0] for w in cal["warnings"]] != [w.split(":")[0] for w in old]:
                for w in cal["warnings"]:
                    logger.warning(w)
        # charge drawn (mAh, solar in less load out), as the battery monitors count it
        mah = np.nancumsum(np.nan_to_num(net_i)) * dt / 3.6
        soc_series = pd.DataFrame(dict(t=state.t, soc=soc, mah=mah))
        bins = performance_bins(self.ac.model, state, mask, self.ac.mass) if mask.sum() > 10 else None
        age = getattr(self.source, "last_message_age", 0.0)
        lost = ([f"no telemetry for {age:.0f} s: everything below is from before then"]
                if np.isfinite(age) and age > LINK_GAP else [])  # fmt: skip
        alarms = lost + ([res["status"]] if res.get("alarm") else []) + list(cal.get("warnings", []))
        alarms += [a for a in [sparse_telemetry(state, mask)] if a]
        alarms += [a for a in [soc_disagreement(est, self.ac.battery)] if a]
        if time.monotonic() - self._restarted < RESTART_SHOWN:
            alarms.append("the autopilot restarted: the charts, energy and battery count start again from there")
        alarms += solar_alarm + (monitor_faults(rep, self._solar_measured) if rep is not None else [])
        with self._latest_lock:  # a prediction that finished during this pass is kept
            pred = self.latest.get("prediction")
            self.latest = dict(status="ok", estimate=est, calibration=cal, residual=res, replay=rep, state=state,
                               prediction=pred, alarms=alarms + (pred.alarms if pred is not None else []), home=home,
                               mission=self.mission(), age=age, soc_series=soc_series,
                               reserve=self.ac.battery.reserve, bins=bins, capacity=self.ac.battery.capacity,
                               errors=self.latest.get("errors", []), updated=time.time())  # fmt: skip
        return self.latest

    def predict(self) -> Prediction | None:
        """The forward prediction from the latest state."""
        lt = self.latest
        state, est = lt.get("state"), lt.get("estimate")
        if state is None or est is None or self.env is None or not np.isfinite(est["alt"]):  # no height before the GPS fix
            return None
        with self._predict_lock:
            # the prediction's own environment: the current wind and the cloud seen; the monitor's stays clear sky
            env0 = self.env
            env = copy.copy(env0)
            t_env = est["t"] - self._t_env0
            recent = state[state.t > state.t.iloc[-1] - 600].dropna(subset=["wind_e", "wind_n"]) if "wind_e" in state else []
            measured_wind = None
            if len(recent) >= 20 and wind_measured(recent).any():
                try:
                    measured_wind = WindProfile.from_state(recent, bin_height=100.0, min_samples=20)
                except ValueError:
                    pass
            fc = self.fc if self.fc is not None and t_env <= self.fc["duration"] else None
            if fc is not None:
                env.wind = blend_wind(fc["wind"], measured_wind, t_env, self.wind_tau)
                env.temperature_offset = fc["air"]["temperature_offset"]
                env.sea_level_pressure = fc["air"]["sea_level_pressure"]
            elif measured_wind is not None:
                env.wind = measured_wind
            wind_source = "measured" if measured_wind is not None else "forecast" if fc is not None else "none"
            seen = state.t[wind_measured(state)]
            wind_age = est["t"] - float(seen.iloc[-1]) if len(seen) else np.inf
            res = lt.get("residual") or {}
            measured = res.get("flight", {}).get("ratio") if res.get("ready") and res["flight"]["seconds"] > 300 else None
            if measured is not None and abs(measured - 1) < 0.02:
                measured = None  # no different from the likely end
            cloud = 1.0
            if env.sun is not None:
                sr = res.get("last_300s", {}).get("solar_ratio", np.nan) if res.get("ready") and self._solar_measured else np.nan
                env.sun = copy.copy(env.sun)
                if fc is not None:
                    env.sun.cloud = blend_cloud(fc["cloud"], sr, t_env, self.cloud_tau) if np.isfinite(sr) else fc["cloud"]
                    cloud = float(env.sun.cloud(t_env))
                elif np.isfinite(sr):
                    cloud = float(np.clip(sr, 0.05, 1.2))
                    env.sun.cloud = cloud
            settings = SimSettings.from_params(self.params(), dt=self.sim_dt, airspeed_scale=self.ac.setup.airspeed_scale,
                                               max_time=self.horizon)  # fmt: skip
            pred = forward_prediction(self.ac.model, self.ac.battery, env, settings, self.mission(), state, est,
                                      t_env=est["t"] - self._t_env0, mass=self.ac.mass, measured_ratio=measured,
                                      scripts=self.ac.scripts, wind_source=wind_source, wind_age=wind_age)  # fmt: skip
            pred.cloud = cloud
            pred.forecast = fc["describe"] if fc is not None else ""
        with self._latest_lock:
            if self.env is not env0:  # the vehicle rebooted meanwhile
                return None
            self.latest = self.latest | dict(prediction=pred)
        return pred

    def _error(self, what: str, e: Exception | None):
        """What is failing now (None: it works again), for the page and, once, for the log."""
        text = f"{what}: {e}" if e is not None else None
        if self._errors.get(what) == text:
            return
        if text is None:
            del self._errors[what]
            logger.info(f"{what}: working again")
        else:
            self._errors[what] = text
            logger.error(text if isinstance(e, ValueError) else f"{text}\n{traceback.format_exc()}")
        self._put(errors=list(self._errors.values()))

    # --- loops ---

    def _loop(self, every: float, fn):
        while not self._stop.is_set():
            t = time.monotonic()
            try:
                fn()
                self._error(fn.__name__, None)
            except Exception as e:
                self._error(fn.__name__, e)
            self._stop.wait(max(every - (time.monotonic() - t), 0.05))

    def start(self) -> LiveMonitor:
        for every, fn in ((self.update_every, self.update), (self.predict_every, self.predict)):
            th = threading.Thread(target=self._loop, args=(every, fn), daemon=True, name=f"live {fn.__name__}")
            th.start()
            self._threads.append(th)
        return self

    def stop(self):
        self._stop.set()
        for th in self._threads:
            th.join(5.0)
        self.source.stop()


__all__ = ["Aircraft", "LiveMonitor", "ResidualLimits", "calibration", "estimate", "residual", "ENDS"]
