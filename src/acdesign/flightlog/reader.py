"""Reading ArduPilot DataFlash (.bin) logs into one DataFrame per message type.

pymavlink (the `flight` extra) parses the log. Reading every message of a 100 MB
log takes about 30 s, so only the message types asked for are read, and the
result is cached as a pickle next to nothing in the repo: in ACDESIGN_CACHE
(default ~/.cache/acdesign/flightlog), keyed on the log's path, size, modification
time and the types read. Logs are often work data; neither they nor the cache
belong in the repository.

Times are in seconds since boot (TimeUS / 1e6), as column `t`.
"""

import hashlib
import os
from dataclasses import dataclass, field
from pathlib import Path

import pandas as pd
from loguru import logger

# The message types the flight state needs (see state.py), plus the mission and
# parameters. Multi-instance types keep their instance column (BAT Inst, ARSP I,
# BARO I, GPS I, XKF* C, IMU I).
DEFAULT_TYPES = (
    "ARSP", "ATT", "BARO", "BAT", "CMD", "CTUN", "GPS", "IMU", "MISE", "MODE",
    "ORGN", "PARM", "POS", "RCOU", "XKF1", "XKF2", "AOA",
)  # fmt: skip

CACHE_VERSION = 1


def cache_dir() -> Path:
    return Path(os.environ.get("ACDESIGN_CACHE", Path.home() / ".cache" / "acdesign")) / "flightlog"


def _cache_path(path: Path, types: tuple[str, ...]) -> Path:
    st = path.stat()
    key = f"{CACHE_VERSION}|{path.resolve()}|{st.st_size}|{st.st_mtime_ns}|{','.join(sorted(types))}"
    return cache_dir() / f"{path.stem}_{hashlib.sha1(key.encode()).hexdigest()[:16]}.pkl"


def _read_bin(path: Path, types: tuple[str, ...]) -> dict[str, pd.DataFrame]:
    try:
        from pymavlink import DFReader
    except ImportError as e:  # pragma: no cover
        raise ImportError("reading ArduPilot logs needs pymavlink: install acdesign[flight]") from e
    log = DFReader.DFReader_binary(str(path), zero_time_base=False)
    rows: dict[str, list[dict]] = {t: [] for t in types}
    wanted = set(types)
    while (m := log.recv_match(type=wanted)) is not None:
        d = m.to_dict()
        d.pop("mavpackettype", None)
        rows[m.get_type()].append(d)
    out = {}
    for t, r in rows.items():
        if not r:
            continue
        df = pd.DataFrame(r)
        if "TimeUS" in df:
            df.insert(0, "t", df.TimeUS / 1e6)
        out[t] = df
    return out


@dataclass
class FlightLog:
    """The messages of one ArduPilot log, one DataFrame per type."""

    path: Path
    messages: dict[str, pd.DataFrame] = field(repr=False)

    @staticmethod
    def read(path: Path | str, types: tuple[str, ...] = DEFAULT_TYPES, cache: bool = True) -> "FlightLog":
        path = Path(path)
        if path.suffix.lower() != ".bin":
            raise ValueError(f"{path}: only DataFlash .bin logs are read so far")
        types = tuple(types)
        cached = _cache_path(path, types)
        if cache and cached.exists():
            logger.debug(f"{path.name}: reading cache {cached}")
            return FlightLog(path, pd.read_pickle(cached))
        logger.info(f"{path.name}: reading {len(types)} message types")
        messages = _read_bin(path, types)
        if cache:
            cached.parent.mkdir(parents=True, exist_ok=True)
            pd.to_pickle(messages, cached)
        return FlightLog(path, messages)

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
