"""Checking the airspeed calibration of the logs a model is fitted to.

The airspeed scale (true / logged airspeed) is the largest systematic error in
a model fitted from flight: drag goes with about the inverse cube of it, and
the fits' low/high ends are statistical only (plan decision 10). So the scale of
each log is estimated from the wind triangle (`estimate_airspeed_scale`) and the
calibration is checked:

- a log's scale differs from 1 by more than `scale` (3%): the logged airspeed
  needs correcting, and ARSPD_RATIO may be wrong;
- a log's wind-triangle rms residual is above `rms` (1.5 m/s): the scale is not
  well determined (too little turning, gusty air or changing wind);
- the logs disagree on the scale by more than `spread` (3%);
- a model is fitted to windows whose scale was not estimated, or whose
  estimated scale was not applied (the windows' `airspeed_scale` differs from
  the estimate by more than `applied`, 0.5%).

The warnings go through loguru and into the model's `source`, so a saved model
says it. The live tool runs the same check on the flight in progress.
"""

from dataclasses import asdict, dataclass, field

import numpy as np
import pandas as pd
from loguru import logger

from .state import estimate_airspeed_scale


@dataclass(frozen=True)
class AirspeedLimits:
    scale: float = 0.03  # |scale - 1|
    rms: float = 1.5  # m/s, wind-triangle residual
    spread: float = 0.03  # max / min scale - 1 between logs
    applied: float = 0.005  # |windows' scale / estimate - 1|


@dataclass
class AirspeedCalibration:
    """The airspeed scale of one log: true over logged airspeed (so 1 is a
    correct ARSPD_RATIO), its wind-triangle rms residual (m/s) and the number of
    samples it was fitted to, with the warnings from checking it alone."""

    log: str
    scale: float
    rms: float
    n: int
    warnings: list[str] = field(default_factory=list)

    def to_dict(self) -> dict:
        return asdict(self)


def check_log(cal: AirspeedCalibration, limits: AirspeedLimits = AirspeedLimits()) -> list[str]:
    """The warnings for one log's calibration on its own."""
    out = []
    if abs(cal.scale - 1) > limits.scale:
        out.append(
            f"{cal.log}: wind-triangle airspeed scale {cal.scale:.3f} differs from 1 by more than "
            f"{limits.scale:.0%}: the logged airspeed needs correcting (ARSPD_RATIO may be wrong)"
        )
    if not cal.rms <= limits.rms:
        out.append(
            f"{cal.log}: wind-triangle rms residual {cal.rms:.2f} m/s is above {limits.rms} m/s: the airspeed "
            "scale is not well determined (too little turning, gusty air or changing wind)"
        )
    return out


def airspeed_calibration(
    state: pd.DataFrame,
    mask: np.ndarray | None = None,
    log: str = "",
    limits: AirspeedLimits = AirspeedLimits(),
    **kwargs,
) -> AirspeedCalibration:
    """Estimate a log's airspeed scale from the wind triangle and check it.

    The scale is relative to the logged airspeed: if `state` already has a scale
    applied (its `airspeed_scale` column), the estimate is multiplied by it.
    Warnings are logged and kept on the result. kwargs go to
    `estimate_airspeed_scale`.
    """
    r = estimate_airspeed_scale(state, mask, **kwargs)
    applied = float(state.airspeed_scale.iloc[0]) if "airspeed_scale" in state else 1.0
    cal = AirspeedCalibration(log, applied * r["scale"], r["rms"], r["n"])
    cal.warnings = check_log(cal, limits)
    for w in cal.warnings:
        logger.warning(w)
    return cal


def check_airspeed_calibration(
    calibrations: list[AirspeedCalibration] | None,
    windows: pd.DataFrame | None = None,
    limits: AirspeedLimits = AirspeedLimits(),
) -> list[str]:
    """The warnings for a model fitted to `windows` from logs with these
    calibrations: each log's own, the spread between logs, and windows whose
    scale was not estimated or not applied.

    The windows' `log` column names their log (when there is one column of logs
    and one calibration, it is taken to be that log's), and their
    `airspeed_scale` column the scale they were made with.
    """
    cals = list(calibrations or [])
    if not cals:
        return ["the model is fitted without the airspeed scale having been estimated: its drag and "
                "propulsion carry an unknown airspeed calibration error"]  # fmt: skip
    out = [w for c in cals for w in check_log(c, limits)]
    scales = np.array([c.scale for c in cals])
    if len(cals) > 1 and scales.max() / scales.min() - 1 > limits.spread:
        listed = ", ".join(f"{c.log} {c.scale:.3f}" for c in cals)
        out.append(f"the logs disagree on the airspeed scale by more than {limits.spread:.0%} ({listed})")
    if windows is None or len(windows) == 0:
        return out
    by_log = {c.log: c for c in cals}
    if "log" in windows:
        groups = windows.groupby("log", sort=False)
    elif len(cals) == 1:
        groups = [(cals[0].log, windows)]
    else:
        return out + ["the windows have no log column, so they can't be matched to their airspeed calibrations"]
    for name, w in groups:
        cal = by_log.get(name)
        if cal is None:
            out.append(f"{name}: its windows are fitted without the airspeed scale having been estimated")
            continue
        if "airspeed_scale" not in w:
            continue
        used = float(w.airspeed_scale.mean())
        if abs(used / cal.scale - 1) > limits.applied:
            out.append(
                f"{name}: its windows use airspeed scale {used:.3f}, not the estimated {cal.scale:.3f} "
                "(the estimate was not applied)"
            )
    return out


def calibration_source(calibrations, warnings: list[str]) -> dict:
    """What goes into a model's `source` about its airspeed calibration."""
    return dict(logs=[c.to_dict() for c in calibrations or []], warnings=warnings)
