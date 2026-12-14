"""Reading ArduPilot DataFlash (.bin) logs, through PyFlightCoach.

`ardupilot_log_reader` (the `flight` extra) parses the log into one DataFrame per
message type, and `flightdata.Flight` puts the signals on one time base. This
module adds a cache and the few things the mission work needs that `Flight`
does not carry: the throttle and angle of attack (added to the `Flight`), the
mission as uploaded, the mission item and the parameters.

Parsing a 100-200 MB log takes 10-20 s, so the parsed messages are cached as a
pickle outside the repo: in ACDESIGN_CACHE (default ~/.cache/acdesign/flightlog),
keyed on the log's path, size, modification time, the types read and the
versions of ardupilot_log_reader and pandas. Logs are
often work data; neither they nor the cache belong in the repository.

Times are in seconds since boot (TimeUS / 1e6): column `t` in the messages, and
`time_flight` in the `Flight`.
"""

import hashlib
import os
from importlib.metadata import PackageNotFoundError, version
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import pandas as pd
from loguru import logger

# What `Flight.from_log` reads, plus the throttle (CTUN), the angle of attack
# vane (AOA), the mission (CMD, MISE) and the parameters.
EXTRA_TYPES = ("CTUN", "AOA", "CMD", "MISE", "PARM")
# Logged signals added to the `Flight`, as {message: {flight column: log field}}.
# Column names are group_name, as flightdata's Fields expects.
EXTRA_COLUMNS = {
    "CTUN": {"ctun_throttle": "ThO", "ctun_airspeed": "As"},  # %, m/s
    "AOA": {"aoa_aoa": "AOA", "aoa_ssa": "SSA"},  # degrees
}

CACHE_VERSION = 3


def cache_dir() -> Path:
    return Path(os.environ.get("ACDESIGN_CACHE", Path.home() / ".cache" / "acdesign")) / "flightlog"


def _versions() -> str:
    out = []
    for pkg in ("ardupilot-log-reader", "pandas"):
        try:
            out.append(version(pkg))
        except PackageNotFoundError:  # pragma: no cover
            out.append("?")
    return ",".join(out)


def _cache_path(path: Path, types: tuple[str, ...]) -> Path:
    st = path.stat()
    key = f"{CACHE_VERSION}|{_versions()}|{path.resolve()}|{st.st_size}|{st.st_mtime_ns}|{','.join(sorted(types))}"
    return cache_dir() / f"{path.stem}_{hashlib.sha1(key.encode()).hexdigest()[:16]}.pkl"


def _imports():
    try:
        from ardupilot_log_reader.reader import Ardupilot
        from flightdata import Flight
    except ImportError as e:  # pragma: no cover
        raise ImportError("reading ArduPilot logs needs flightdata: install acdesign[flight]") from e
    return Ardupilot, Flight


@dataclass
class FlightLog:
    """The messages of one ArduPilot log, as parsed by ardupilot_log_reader.
    `flight()` gives it as a flightdata `Flight`, with the mission item added
    (column `mission_item`)."""

    path: Path
    parser: object = field(repr=False)  # ardupilot_log_reader.Ardupilot
    _flight: object = field(default=None, repr=False, compare=False)

    @staticmethod
    def read(path: Path | str, extra_types: tuple[str, ...] = EXTRA_TYPES, cache: bool = True) -> "FlightLog":
        Ardupilot, Flight = _imports()
        path = Path(path)
        if path.suffix.lower() != ".bin":
            raise ValueError(f"{path}: only DataFlash .bin logs are read so far")
        types = tuple(sorted(set(Flight.ardupilot_types) | set(extra_types)))
        cached = _cache_path(path, types)
        if cache and cached.exists():
            logger.debug(f"{path.name}: reading cache {cached}")
            return FlightLog(path, Ardupilot(**pd.read_pickle(cached)))
        logger.info(f"{path.name}: parsing {len(types)} message types")
        parser = Ardupilot.parse(str(path), types=list(types))
        for df in parser.dfs.values():
            if "TimeUS" in df:
                df.insert(0, "t", df.TimeUS / 1e6)
        if cache:
            cached.parent.mkdir(parents=True, exist_ok=True)
            # the parser's fields, not the parser: ardupilot_log_reader 0.4.1's
            # Ardupilot recurses in __getattr__ when unpickled
            pd.to_pickle(dict(filename=parser.filename, dfs=parser.dfs, source=parser.source), cached)
        return FlightLog(path, parser)

    @property
    def messages(self) -> dict[str, pd.DataFrame]:
        return self.parser.dfs

    def flight(self, **columns: dict[str, str]):
        """The log as a `flightdata.Flight`, with EXTRA_COLUMNS and any `columns`
        ({message: {flight column: log field}}) added. Kept for the next call
        when no `columns` are given."""
        if not columns and self._flight is not None:
            return self._flight
        _, Flight = _imports()
        extra = {k: v for k, v in (EXTRA_COLUMNS | columns).items() if k in self}
        fl = Flight.from_log(self.parser, **extra)
        if "MISE" in self:  # the mission item, held from each change (as telemetry's MISSION_CURRENT gives it)
            m = self["MISE"].sort_values("t")
            i = np.searchsorted(m.t.to_numpy(), fl.data.time_flight.to_numpy(), side="right") - 1
            fl.data["mission_item"] = np.where(i >= 0, m.CNum.to_numpy()[np.clip(i, 0, None)], np.nan)
        if not columns:
            self._flight = fl
        return fl

    def __contains__(self, name: str) -> bool:
        return name in self.messages

    def __getitem__(self, name: str) -> pd.DataFrame:
        try:
            return self.messages[name]
        except KeyError:
            raise KeyError(f"{self.path.name} has no {name} messages (or they were not read)") from None

    def instance(self, name: str, i: int = 0) -> pd.DataFrame:
        """One instance of a multi-instance message (BAT Inst, ARSP/BARO/GPS/IMU I, XKF C)."""
        df = self[name]
        for col in ("Inst", "I", "C"):
            if col in df:
                return df[df[col] == i].reset_index(drop=True)
        return df

    @property
    def params(self) -> dict[str, float]:
        """The parameters, the last value logged for each."""
        if "PARM" not in self:
            return {}
        p = self["PARM"]
        return dict(zip(p.Name, p.Value))

    @property
    def mission(self) -> pd.DataFrame:
        """The mission as uploaded: the CMD messages with the highest-numbered upload kept."""
        if "CMD" not in self:
            return pd.DataFrame()
        cmd = self["CMD"]
        return cmd.drop_duplicates("CNum", keep="last").sort_values("CNum").reset_index(drop=True)
