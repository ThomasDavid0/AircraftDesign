"""After a flight: the logs against the aircraft's model, and the model fitted
to them.

`fit_logs` takes the aircraft file's model as the prediction and reads each log
(.bin, or a .tlog, which has fewer samples but is on the laptop as soon as the
aircraft lands). For each it:

- estimates the airspeed scale from the wind triangle and applies it, when the
  flight has turned enough to say (as the live tool decides it), else keeps the
  aircraft file's scale and says so;
- cuts the steady glides and steady powered flight into windows
  (flightlog.steady_windows);
- sums the measured load and solar energy against the model along the flight
  (mission.replay), and fits the pack's resistance.

Then it fits, from the logs given to fit (`check` logs only test the result):

- hybrid: the predicted polar with the propulsion fitted to the powered
  windows. It needs no glides, and is the model carried forward by default, as
  for MACE0 (docs/plans/mission-model.md, decision 10);
- flight: the polar fitted to the glides too. Glides with the prop
  freewheeling carry its drag: name those logs in `freewheeling` and they are
  left out of the polar.

Too few windows is not an error: the report says what is missing.

    acdesign-fit aircraft.json flight1.bin flight2.bin --check flight3.bin

writes to a new folder in flight_test_data/ next to the aircraft file (never
committed: logs and what is fitted to them are work data): report.md, charts.html, the models,
and an aircraft file for the live tool that uses the fitted model.
"""

from __future__ import annotations

import argparse
import json
import time
from dataclasses import dataclass, field, replace
from functools import partial
from pathlib import Path

import numpy as np
import pandas as pd
from loguru import logger

from acdesign.flightlog import AirspeedCalibration, FlightLog, LogSetup, flight_state, steady_windows
from acdesign.flightlog.state import known_samples
from acdesign.live.monitor import Aircraft, calibration
from acdesign.mission.battery import fit_resistance
from acdesign.mission.replay import airborne, log_utc, monitor_faults, replay, replay_environment, replay_summary
from acdesign.performance.fit import binned, compare, model_from_flight
from acdesign.performance.model import ENDS, PerformanceModel

MIN_WINDOWS = 5  # of a kind, to fit to them (performance.fit)
GOOD_WINDOWS = 30  # of a kind, below which the report asks for more
EFFICIENCY = (0.15, 0.9)  # overall, battery to thrust power: a likely fit outside it is rejected
FULL_THROTTLE = 95.0  # %: the motor's most power is measured at or above it
FULL_THROTTLE_TIME = 10.0  # s of it in one flight, for a figure that is not the spin-up's peak
LOW_SOLAR = 0.85  # measured over clear-sky solar energy below which the report says the fitted model doesn't have it


@dataclass
class LogResult:
    """One log's flight state, windows and figures."""

    name: str
    state: pd.DataFrame = field(repr=False)
    glides: pd.DataFrame = field(repr=False)
    powered: pd.DataFrame = field(repr=False)
    calibration: AirspeedCalibration | None  # None when the flight did not turn enough to estimate it
    summary: dict
    notes: list[str]


@dataclass
class FitResult:
    predicted: PerformanceModel
    logs: list[LogResult]
    check: list[LogResult]
    models: dict[str, PerformanceModel]  # "hybrid" and "flight", those that could be fitted
    comparison: pd.DataFrame
    notes: list[str]
    mass: float

    @property
    def resistance(self) -> float | None:
        r = [x.summary["resistance"] for x in self.logs if np.isfinite(x.summary["resistance"])]
        return float(np.median(r)) if r else None


def _read(path: Path) -> list[tuple]:
    """(source for flight_state, UTC at boot or None, sample rate) of each time the
    aircraft was switched on in the file: one in a .bin, any number in a .tlog."""
    if path.suffix.lower() == ".tlog":
        from acdesign.live.sources import tlog_records

        out = []
        for rec in tlog_records(path):  # with the throttle and the other live columns
            if len(rec):
                off = rec.utc_offset()
                out.append((rec.flight(), pd.Timestamp(off, unit="s", tz="UTC") if off is not None else None, 5.0))
        if not out:
            raise ValueError(f"{path.name}: no telemetry from an aircraft in it")
        return out
    log = FlightLog.read(path)
    try:
        utc = log_utc(log)
    except (KeyError, ValueError) as e:
        logger.warning(f"{path.name}: no time of day, so no solar comparison ({e})")
        utc = None
    return [(log, utc, 10.0)]


def analyse_state(name: str, make_state, model: PerformanceModel, setup: LogSetup, mass: float,
                  utc: pd.Timestamp | None = None, scale: float | None = None,
                  temperature: float | None = None) -> LogResult:  # fmt: skip
    """One flight. make_state(LogSetup) gives its flight_state; utc is the time
    at boot; scale fixes the airspeed scale instead of estimating it;
    temperature (degrees C) is the air's at the field, which sets the density
    (without it the standard atmosphere's, or the aircraft file's offset)."""
    notes = []
    state = make_state(setup)
    if temperature is not None:
        isa_ground = float(state.temperature[state.alt.idxmin()]) - setup.temperature_offset
        setup = replace(setup, temperature_offset=temperature + 273.15 - isa_ground)
        state = make_state(setup)
    if "throttle" not in state:
        raise ValueError(f"{name}: no throttle in the log, so glides can't be told from powered flight")
    fly = airborne(state)
    if not fly.any():
        raise NeverFlew(f"{name}: the aircraft never flew (true airspeed above 8 m/s, 10 m up)")
    cal = None
    c = calibration(state, name=name)
    if c["ready"]:
        cal = AirspeedCalibration(name, c["scale"], c["rms"], int(c["seconds"] * 5))
    elif scale is None:
        notes.append(f"airspeed scale not estimated ({c['status'].removeprefix('waiting: ')}): {setup.airspeed_scale:.3f} from the aircraft file is used")
    use = scale if scale is not None else cal.scale if cal is not None else setup.airspeed_scale
    if use != setup.airspeed_scale:
        state = make_state(replace(setup, airspeed_scale=use))
        fly = airborne(state)
    if cal is not None:
        from acdesign.flightlog.calibration import check_log

        cal.warnings = check_log(cal)
        notes += [w.split(": ", 1)[1] for w in cal.warnings]
    known = known_samples(state)
    d = state[fly & known].reset_index(drop=True)
    lost = float((fly & ~known).sum() * np.median(np.diff(state.t)))
    if lost > 0:
        notes.append(f"{lost:.0f} s of the flight are missing (telemetry dropouts) and left out")
    glides, powered = (steady_windows(d, k).assign(log=name) for k in ("glide", "powered"))
    env = None
    if utc is not None and model.solar is not None:
        env = replay_environment(state, utc)
    along = replay(model, state, env, mass, mask=fly)
    rep = replay_summary(along)
    solar_measured = env is not None and bool(setup.solar_batteries)
    faults = monitor_faults(along, solar_measured=solar_measured)
    notes += faults
    try:
        resistance = fit_resistance(d)["resistance"]
        if not 0 < resistance < 1:
            notes.append(f"the fitted pack resistance is {resistance:.3f} ohm, which can't be right: check the battery monitors")
            resistance = np.nan
    except ValueError as e:
        notes.append(f"pack resistance not fitted: {e}")
        resistance = np.nan
    if rep["load_measured"] <= 0.1:
        notes.append("the propulsion battery monitors measured no energy: check propulsion_batteries in the aircraft file")
    # the motor's most power: the median at full throttle, as the peak is the spin-up's
    at_full = d.power_prop[d.throttle >= FULL_THROTTLE]
    full_time = len(at_full) * float(np.median(np.diff(d.t)))
    # with a monitor that looks wrong the ratio says nothing about the cells
    if solar_measured and not faults and np.isfinite(rep["solar_ratio"]) and rep["solar_ratio"] < LOW_SOLAR:
        notes.append(f"the solar power was {rep['solar_ratio']:.2f} of the clear-sky model's. The fitted models keep the "
                     "predicted cells, so if the sky was clear, plans made with them count on too much: lower cell_power")  # fmt: skip
    summary = rep | dict(
        log=name, airspeed_scale=use, rms=cal.rms if cal is not None else np.nan, glides=len(glides), powered=len(powered),
        max_power=float(at_full.median()) if full_time >= FULL_THROTTLE_TIME else np.nan, full_throttle_s=full_time,
        full_throttle_rho=float(d.rho[at_full.index].median()) if len(at_full) else np.nan, max_throttle=float(d.throttle.max()), resistance=resistance,
        min_eas=float(d.eas.quantile(0.01)), max_eas=float(d.eas.quantile(0.99)),
        max_height=float(d.alt.max() - state.alt.min()),
    )  # fmt: skip
    return LogResult(name, state, glides, powered, cal, summary, notes)


class NeverFlew(ValueError):
    """There is no flight in the log."""


def analyse_log(path: Path | str, ac: Aircraft, mass: float, scale: float | None = None,
                temperature: float | None = None) -> list[LogResult]:  # fmt: skip
    """The flights in a log file: one, unless a .tlog went on through a restart of the aircraft."""
    path = Path(path)
    parts = _read(path)
    out = []
    for i, (source, utc, rate) in enumerate(parts, 1):
        name = path.name if len(parts) == 1 else f"{path.name} part {i}"
        try:
            out.append(analyse_state(name, partial(flight_state, source, rate=rate, name=name), ac.model, ac.setup, mass,
                                     utc, scale, temperature))  # fmt: skip
        except NeverFlew:
            if len(parts) == 1:
                raise
            logger.info(f"{name} of {len(parts)}: the aircraft was switched on but did not fly")
        except ValueError as e:  # a few seconds on the bench: not worth the flights either side
            if len(parts) == 1:
                raise
            logger.warning(f"{name} of {len(parts)} left out: {e}")
    if not out:
        raise NeverFlew(f"{path.name}: no flight that can be used in any of the {len(parts)} times it was switched on")
    return out


def _all(logs: list[LogResult], kind: str) -> pd.DataFrame:
    w = [getattr(x, kind) for x in logs if len(getattr(x, kind))]
    return pd.concat(w, ignore_index=True) if w else pd.DataFrame()


def fit_results(ac: Aircraft, logs: list[LogResult], check: list[LogResult] = (), freewheeling: list[str] = (),
                mass: float | None = None, name: str | None = None) -> FitResult:  # fmt: skip
    """The models fitted to analysed logs, and every model against every window."""
    pred = ac.model
    mass = mass if mass is not None else ac.mass if ac.mass is not None else pred.mass
    if ac.props is None:
        raise ValueError('the aircraft file has no "props": {"n": 1, "diameter": metres}, needed to fit the propulsion')
    # a file's name stands for all the flights in it
    names = [x.name for x in [*logs, *check]]
    freewheeling = {n for f in freewheeling for n in [x for x in names if x == f or x.startswith(f"{f} part ")] or [f]}
    unknown = freewheeling - set(names)
    if unknown:
        raise ValueError(f"freewheeling names logs that were not given: {', '.join(sorted(unknown))}")
    name = name or pred.name.removesuffix(" predicted")
    notes, models = [], {}
    glides, powered = _all(logs, "glides"), _all(logs, "powered")
    folded = glides[~glides.log.isin(freewheeling)] if len(glides) else glides
    cals = [x.calibration for x in logs if x.calibration is not None]
    if len(powered) < MIN_WINDOWS:
        notes.append(f"{len(powered)} steady powered windows, need {MIN_WINDOWS}: no model fitted. Fly level legs at constant "
                     "airspeed, 10 s or longer.")  # fmt: skip
    else:
        climbs = [x.summary for x in logs if np.isfinite(x.summary["max_power"])]
        most = max(climbs, key=lambda s: s["max_power"]) if climbs else None
        if most is not None:
            notes.append(f"the motor power limit is {most['max_power']:.0f} W, measured at an air density of {most['full_throttle_rho']:.2f} "
                         "kg/m^3 and held at every height. A prop at full throttle takes less power in thinner air, so climbs at "
                         "altitude are predicted too well")  # fmt: skip
        else:
            notes.append(f"no flight held full throttle for {FULL_THROTTLE_TIME:.0f} s, so the fitted models have no motor power limit: a mission's climbs are "
                         "not checked against it")  # fmt: skip
        off = float(glides.power_prop.median()) if len(glides) else pred.propulsion["likely"].off_power
        if not len(glides):
            notes.append(f"no glides: the motor-off power ({off:.0f} W) is the prediction's")
        files = ", ".join(x.name for x in logs)
        common = dict(mass=mass, S=pred.S, chord=pred.chord, cl_max=pred.cl_max, n_props=ac.props[0], diameter=ac.props[1],
                      max_power=most["max_power"] if most is not None else np.inf, off_power=off,
                      airspeed_calibration=cals)  # fmt: skip
        try:
            models["hybrid"] = model_from_flight(glides, powered, f"{name} hybrid", **common, polars=pred.polars,
                                                 source=f"predicted polar; propulsion fitted to {files}")  # fmt: skip
        except ValueError as e:
            notes.append(f"no hybrid model: {e}. The predicted drag may be too low, or the airspeed or mass wrong.")
        if len(folded) < MIN_WINDOWS:
            notes.append(f"{len(folded)} steady glide windows with the prop folded, need {MIN_WINDOWS}: no polar fitted. Cut the "
                         "motor for 15 s or longer, wings level, at constant airspeed.")  # fmt: skip
        else:
            try:
                models["flight"] = model_from_flight(folded, powered, f"{name} flight", **common,
                                                     source=f"polar fitted to the glides and propulsion to the powered "
                                                     f"windows of {files}; CLmax from the prediction")  # fmt: skip
            except ValueError as e:
                notes.append(f"no flight model: {e}")
        for k, m in list(models.items()):
            m.solar = pred.solar
            eff = m.propulsion["likely"].efficiency
            if not EFFICIENCY[0] <= eff <= EFFICIENCY[1]:
                del models[k]
                notes.append(f"{k} model rejected: its overall efficiency came out at {eff:.2f}, which can't be right. Check "
                             "propulsion_batteries, the mass, the airspeed scale and the drag.")  # fmt: skip
    # from the flights that measured it, if any did
    used = float(np.median([x.summary["airspeed_scale"] for x in ([x for x in logs if x.calibration is not None] or logs)]))
    if abs(used / ac.setup.airspeed_scale - 1) > 0.005:
        notes.append(f"the models are fitted to airspeeds corrected by {used:.3f}, but the new aircraft file keeps "
                     f"{ac.setup.airspeed_scale:.3f}. Before using it do one of these, not both: multiply ARSPD_RATIO by "
                     f"{(used / ac.setup.airspeed_scale) ** 2:.3f}, or set airspeed_scale to {used:.3f} in the aircraft file"
                     + (". The sensor reads high: until then the aircraft flies slower, nearer its stall, than it shows"
                        if used < ac.setup.airspeed_scale else ""))  # fmt: skip
    for kind, w in (("glide", folded), ("powered", powered)):
        if MIN_WINDOWS <= len(w) < GOOD_WINDOWS:
            notes.append(f"only {len(w)} {kind} windows: aim for {GOOD_WINDOWS} or more, over all the test airspeeds")
    rows = []
    for m in (pred, *models.values()):
        for label, w in (("glides", folded), ("glides, freewheeling", glides[glides.log.isin(freewheeling)] if len(glides) else glides),
                         ("powered", powered), ("check glides", _all(check, "glides")), ("check powered", _all(check, "powered"))):  # fmt: skip
            if len(w) == 0:
                continue
            x = compare(m, w, mass)
            b = binned(x)
            rows.append(dict(model=m.name, windows=label, n=len(x), ratio=x.measured.sum() / x.likely.sum(),
                             bins_in_band=f"{int(b.inside.sum())} of {len(b)}"))  # fmt: skip
    return FitResult(pred, list(logs), list(check), models, pd.DataFrame(rows), notes, mass)


def fit_logs(ac: Aircraft, logs, check=(), freewheeling=(), mass: float | None = None, scale: float | None = None,
             name: str | None = None, temperature: float | None = None) -> FitResult:  # fmt: skip
    """The models fitted to log files. A flight that did not turn enough to
    estimate its airspeed scale takes the other flights' (the median, of those
    fitted to if any of them has one), so that all are on the same footing."""
    m = mass if mass is not None else ac.mass if ac.mass is not None else ac.model.mass
    fitted, checked = ([(p, analyse_log(p, ac, m, scale, temperature)) for p in paths] for paths in (logs, check))
    if scale is None:
        measured = [[x.summary["airspeed_scale"] for _, xs in part for x in xs if x.calibration is not None] for part in (fitted, checked)]
        if any(measured):
            others = float(np.median(measured[0] or measured[1]))
            for path, xs in (*fitted, *checked):
                if all(x.calibration is not None for x in xs):
                    continue
                again = {x.name: x for x in analyse_log(path, ac, m, others, temperature)}
                for i, x in enumerate(xs):
                    if x.calibration is None and x.name in again:
                        xs[i] = again[x.name]
                        xs[i].notes.insert(0, f"airspeed scale not estimated from this flight: the other flights' {others:.3f} is used")
    return fit_results(ac, [x for _, xs in fitted for x in xs], [x for _, xs in checked for x in xs], freewheeling, m, name)


# --- the report ----------------------------------------------------------------------


def _describe(m: PerformanceModel) -> list[str]:
    out = []
    for end in ENDS:
        pol, prop = m.polars[end], m.propulsion[end]
        a = f"{pol.cd0:.4f}, {pol.k:.4f}" if hasattr(pol, "cd0") else "predicted"
        b = f"{prop.efficiency:.2f} | {prop.idle_power:.0f}" if hasattr(prop, "efficiency") else "- | -"
        out.append(f"| {m.name} | {end} | {a} | {b} | {prop.off_power:.0f} |")
    return out


def _n(v, fmt="{:.2f}") -> str:
    return fmt.format(v) if np.isfinite(v) else "-"


def to_markdown(r: FitResult, ac: Aircraft) -> str:
    out = [f"# Flight test report: {r.predicted.name}", "", "Work data: keep it out of the public repository.", "",
           f"Mass {r.mass:g} kg. Prediction: {r.predicted.source.get('note', 'no source given')}.", ""]  # fmt: skip
    if ac.unconfirmed:
        out += [f"**The prediction still has placeholders ({', '.join(ac.unconfirmed)}), so its ratios below say little.** The "
                "fitted propulsion takes up the difference only near the conditions flown.", ""]  # fmt: skip
    out += ["## Flights", "",
            "Energy in Wh over the airborne part; ratios are measured over the prediction.", "",
            "| Log | Minutes | Motor off | EAS (m/s) | Height (m) | Load | Load ratio | Solar | Solar ratio | Airspeed scale (rms) | "
            "Glide / powered windows | Pack ohm |",
            "| --- | ---: | ---: | --- | ---: | ---: | ---: | ---: | ---: | --- | --- | ---: |"]  # fmt: skip
    for x in [*r.logs, *r.check]:
        s = x.summary
        tag = " (check)" if x in r.check else ""
        out.append(f"| {x.name}{tag} | {s['duration_min']:.1f} | {s['motor_off_min']:.1f} | {s['min_eas']:.0f}-{s['max_eas']:.0f} | "
                   f"{s['max_height']:.0f} | {s['load_measured']:.1f} | {_n(s['load_ratio'])} | {s['solar_measured']:.1f} | "
                   f"{_n(s['solar_ratio'])} | {s['airspeed_scale']:.3f} ({_n(s['rms'])}) | {s['glides']} / {s['powered']} | "
                   f"{_n(s['resistance'], '{:.3f}')} |")  # fmt: skip
    notes = r.notes + [f"{x.name}: {n}" for x in [*r.logs, *r.check] for n in x.notes]
    if notes:
        out += ["", "## To look at", ""] + [f"- {n}" for n in notes]
    if len(r.comparison):
        out += ["", "## Measured over model", "",
                "CD for glides, battery power for powered flight, summed over the steady windows. The last column counts the "
                "2 m/s airspeed bins whose mean is inside the model's low-high range.", "",
                "| Model | Windows | Number | Measured / model | Bins in range |", "| --- | --- | ---: | ---: | --- |"]  # fmt: skip
        out += [f"| {c.model} | {c.windows} | {c.n} | {c.ratio:.2f} | {c.bins_in_band} |" for c in r.comparison.itertuples()]
    if r.models:
        out += ["", "## Fitted models", "", "The range is the scatter of the windows only: an airspeed, mass or steady "
                "vertical-air error is not in it.", "",
                "| Model | End | CD0, k | Overall efficiency | Motor running, no thrust (W) | Motor off (W) |",
                "| --- | --- | --- | ---: | ---: | ---: |"]  # fmt: skip
        for m in r.models.values():
            out += _describe(m)
    return "\n".join(out) + "\n"


def charts(r: FitResult):
    """Glide CD against CL and level-equivalent power against airspeed, measured and modelled."""
    from plotly.subplots import make_subplots

    from acdesign.performance.fit import glide_points

    colours = {"predicted": "#eb6834", "hybrid": "#008300", "flight": "#2a78d6"}
    models = {"predicted": r.predicted} | r.models
    fig = make_subplots(1, 2, subplot_titles=("Glides: drag coefficient", "Powered: battery power, measured over model"))
    glides, powered = _all(r.logs, "glides"), _all(r.logs, "powered")
    if len(glides):
        for log, w in glides.groupby("log"):
            p = glide_points(w, r.mass, r.predicted.S, r.predicted.chord)
            fig.add_scatter(x=p.cl, y=p.cd, mode="markers", name=f"glides, {log}", marker=dict(size=7, opacity=0.5), row=1, col=1)
        p = glide_points(glides, r.mass, r.predicted.S, r.predicted.chord)
        cl = np.linspace(p.cl.min(), p.cl.max(), 40)
        for k, m in models.items():
            if k != "hybrid":  # it has the predicted polar
                fig.add_scatter(x=cl, y=m.polars["likely"].cd(cl, float(p.re.median())), mode="lines", name=f"{k} polar",
                                line=dict(color=colours[k]), row=1, col=1)  # fmt: skip
    if len(powered):
        for k, m in models.items():
            c = compare(m, powered, r.mass)
            fig.add_scatter(x=c.tas, y=c.ratio, mode="markers", name=f"powered, over {k}",
                            marker=dict(size=7, opacity=0.5, color=colours[k]), row=1, col=2)  # fmt: skip
        fig.add_hline(y=1, line=dict(color="#8a8984", width=1), row=1, col=2)
    fig.update_xaxes(title="CL", row=1, col=1)
    fig.update_yaxes(title="CD", row=1, col=1)
    fig.update_xaxes(title="true airspeed (m/s)", row=1, col=2)
    fig.update_yaxes(title="measured / model", row=1, col=2)
    fig.update_layout(template="plotly_white", height=600)
    return fig


def write_outputs(r: FitResult, ac: Aircraft, aircraft_path: Path, out: Path, use: str = "hybrid") -> list[Path]:
    """The report, the charts, the models and an aircraft file that uses the `use` model."""
    if (out / "report.md").exists():
        raise ValueError(f"{out} already holds a report: give another folder")
    out.mkdir(parents=True, exist_ok=True)
    files = [out / "report.md", out / "charts.html"]
    files[0].write_text(to_markdown(r, ac), encoding="utf-8")
    charts(r).write_html(files[1], include_plotlyjs=True)  # opens with no internet
    for k, m in r.models.items():
        files.append(m.save(out / f"model_{k}.json"))
    if use in r.models:
        c = json.loads(aircraft_path.read_text(encoding="utf-8"))
        c["model"] = f"model_{use}.json"
        c["mass"] = r.mass
        if c.get("waypoints") and not Path(c["waypoints"]).is_absolute():
            c["waypoints"] = str((aircraft_path.parent / c["waypoints"]).resolve())
        if r.resistance is not None:
            c.setdefault("battery", {})["resistance"] = round(r.resistance, 4)
        files.append(out / "aircraft.json")
        files[-1].write_text(json.dumps(c, indent=2) + "\n", encoding="utf-8")
    return files


def main(argv=None):
    ap = argparse.ArgumentParser(prog="acdesign-fit", description="Logs against the model, and the model fitted to them")
    ap.add_argument("aircraft", type=Path, help="aircraft file, with the predicted model")
    ap.add_argument("logs", type=Path, nargs="+", help=".bin or .tlog files to fit to")
    ap.add_argument("--check", type=Path, nargs="+", default=[], help="logs to test the fitted models on, not fitted to")
    ap.add_argument("--freewheeling", nargs="+", default=[], metavar="LOG", help="names of logs whose glides had the prop turning, as the report gives them")
    ap.add_argument("--mass", type=float, help="take-off mass flown, kg (default: the aircraft file's)")
    ap.add_argument("--airspeed-scale", type=float, help="true over logged airspeed, instead of each log's own estimate")
    ap.add_argument("--temperature", type=float, metavar="DEGC", help="air temperature at the field, for the density (default: the "
                    "standard atmosphere's); 10 degrees out moves the airspeed scale by about 1.8%%")  # fmt: skip
    ap.add_argument("--use", choices=["hybrid", "flight"], default="hybrid", help="the model the new aircraft file uses")
    ap.add_argument("--out", type=Path, help="a new output folder (default: flight_test_data/fit_DATE_TIME next to the aircraft file)")
    a = ap.parse_args(argv)
    missing = [str(p) for p in [a.aircraft, *a.logs, *a.check] if not p.exists()]
    if missing:
        ap.error(f"not found: {', '.join(missing)}")
    ac = Aircraft.from_json(a.aircraft)
    out = a.out or a.aircraft.parent / "flight_test_data" / f"fit_{time.strftime('%Y%m%d_%H%M%S')}"
    try:
        r = fit_logs(ac, a.logs, a.check, [Path(f).name for f in a.freewheeling], a.mass, a.airspeed_scale, temperature=a.temperature)
        files = write_outputs(r, ac, a.aircraft, out, a.use)
    except ValueError as e:  # a log or an aircraft file that can't be used: the message says why
        ap.exit(1, f"acdesign-fit: {e}\n")
    print(to_markdown(r, ac))
    print("written: " + ", ".join(str(f) for f in files))
    if a.use not in r.models:
        print(f"no {a.use} model, so no new aircraft file: keep using {a.aircraft}")


if __name__ == "__main__":
    main()
