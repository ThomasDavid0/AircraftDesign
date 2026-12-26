"""Missions: Mission Planner `.waypoints` files and scripted patterns, as legs
for the simulator.

A `.waypoints` file ("QGC WPL 110") has one item per line: index, current,
frame, command, param1-4, latitude, longitude, altitude, autocontinue. Item 0
is home (altitude AMSL). `read_waypoints` reads it into a `Mission`, and
`Mission.legs()` turns the items into legs, in the simulator's frame (x east,
y north from home, heights AMSL):

| Command | Leg |
| --- | --- |
| NAV_TAKEOFF (22) | `Takeoff`: climb straight ahead to the altitude |
| NAV_WAYPOINT (16) | `Goto` (param1 hold time is flown as a loiter) |
| NAV_LOITER_UNLIM (17) | `Loiter`, unlimited |
| NAV_LOITER_TURNS (18) | `Loiter` for param1 turns |
| NAV_LOITER_TIME (19) | `Loiter` for param1 seconds |
| NAV_LOITER_TO_ALT (31) | `Loiter` until the altitude is reached |
| NAV_RETURN_TO_LAUNCH (20) | `Goto` home at RTL_ALTITUDE, then `Land` |
| NAV_LAND (21) | `Land` at the point |
| DO_CHANGE_SPEED (178) | `SetSpeed` (airspeed, param2; -2 is the cruise airspeed again). A ground speed (param1 1) only sets ArduPlane's minimum ground speed: skipped, with a warning |
| DO_JUMP (177) | the items repeated param2 times (-1: `max_repeats`) |
| NAV_SCRIPT_TIME (42702) | a `Pattern`, if `scripts` says how its command flies |

Loiter radius is param3 (param2 for LOITER_TO_ALT), negative for
anticlockwise; zero takes WP_LOITER_RAD. Altitudes in a relative frame are
above home; terrain-relative ones are taken as relative, with a warning. Other
commands are skipped with a warning.

A path flown by a Lua script can't be read from the file: describe it as a
`Pattern` (a duration or a number of laps, the airspeed, the bank angle and the
height band), flown as circles of the radius the speed and bank give. A script
that flies a NAV_SCRIPT_TIME item (param1 the script's command, param2 its
time, param3-4 and x-y its arguments) is described by a function given to
`Mission.legs(scripts={command: describe})`, which takes the item, where the
aircraft is when it starts (x, y), the altitude and home's, and returns the
Pattern (`circles_script` for examples/sitl/scripts/pattern_circles.lua).
"""

from dataclasses import dataclass, field, replace
from pathlib import Path

import geometry as g
import numpy as np
from loguru import logger

G = 9.80665

WAYPOINT, LOITER_UNLIM, LOITER_TURNS, LOITER_TIME, RTL, LAND, TAKEOFF = 16, 17, 18, 19, 20, 21, 22
LOITER_TO_ALT, DO_JUMP, DO_CHANGE_SPEED, DO_LAND_START = 31, 177, 178, 189
NAV_SCRIPT_TIME = 42702
GLOBAL_FRAMES = {0, 5}  # AMSL
RELATIVE_FRAMES = {3, 6}
TERRAIN_FRAMES = {10, 11}


@dataclass
class MissionItem:
    seq: int
    command: int
    frame: int
    params: tuple[float, float, float, float]
    lat: float
    lon: float
    alt: float


# --- legs ----------------------------------------------------------------------------


@dataclass
class Takeoff:
    alt: float  # m AMSL
    item: int = -1


@dataclass
class Goto:
    x: float  # m east of home
    y: float  # m north of home
    alt: float  # m AMSL
    item: int = -1


@dataclass
class Loiter:
    """Circle (x, y) at radius (m, negative anticlockwise) for `turns` or
    `time` (s), until `alt` is reached (to_alt), or without end (unlimited)."""

    x: float
    y: float
    alt: float
    radius: float
    turns: float | None = None
    time: float | None = None
    to_alt: bool = False
    item: int = -1
    scaled: bool = True  # ArduPlane's L1 loiter (radius x EAS2TAS^2); False for a path of fixed geometry

    @property
    def unlimited(self) -> bool:
        return self.turns is None and self.time is None and not self.to_alt


@dataclass
class Land:
    x: float
    y: float
    item: int = -1


@dataclass
class SetSpeed:
    airspeed: float | None  # m/s EAS; None: back to the cruise airspeed
    item: int = -1


@dataclass
class Pattern:
    """A scripted path described by what matters for energy: flown for
    `duration` s or `laps` circles at `airspeed` (the EAS command) and `bank`
    (radians) within a height band, about (x, y). Flown at the middle of the
    band as circles of the radius the airspeed and bank give (fixed: a script
    commands its geometry; set `radius_m` to give it instead). After it the
    airspeed command goes back to what it was, as after a script's item
    (NAV_SCRIPT_TIME)."""

    x: float
    y: float
    airspeed: float
    bank: float
    height_min: float  # m AMSL
    height_max: float
    duration: float | None = None
    laps: float | None = None
    name: str = "pattern"
    item: int = -1
    radius_m: float | None = None  # m, negative anticlockwise; else from the airspeed and bank, clockwise

    @property
    def radius(self) -> float:
        return self.radius_m if self.radius_m is not None else self.airspeed**2 / (G * np.tan(self.bank))

    def as_loiter(self) -> Loiter:
        alt = (self.height_min + self.height_max) / 2
        return Loiter(self.x, self.y, alt, self.radius, turns=self.laps, time=self.duration, item=self.item,
                      scaled=False)  # fmt: skip

    def as_legs(self) -> list:
        """The airspeed command and the circles."""
        return [SetSpeed(self.airspeed, self.item), self.as_loiter()]


Leg = Takeoff | Goto | Loiter | Land | SetSpeed | Pattern


def circles_script(item: "MissionItem", xy: tuple[float, float], alt: float, home_alt: float | None = None) -> Pattern:
    """The Pattern of examples/sitl/scripts/pattern_circles.lua's NAV_SCRIPT_TIME
    item: circles about where the item starts (xy), radius param3 (m, negative
    anticlockwise), airspeed param4 (m/s EAS), height x (m above home; the
    file's latitude column) for y seconds (the longitude column; else the
    timeout, param2). Without home_alt the height is taken as the altitude
    the aircraft is at."""
    _, timeout, radius, eas = item.params
    height, duration = float(item.lat), float(item.lon)
    h = (home_alt + height) if home_alt is not None else alt
    return Pattern(xy[0], xy[1], eas, 0.0, h, h, duration=duration if duration > 0 else timeout, radius_m=radius,
                   name="circles script")  # fmt: skip


SCRIPTS = {"circles": circles_script}  # by name, for aircraft files


# --- missions ------------------------------------------------------------------------


def local(gps: g.GPS, home: g.GPS) -> tuple[float, float]:
    """(east, north) of a point from home, m."""
    d = gps - home  # north, east, down
    return float(d.y[0]), float(d.x[0])


@dataclass
class Mission:
    home: g.GPS
    items: list[MissionItem] = field(default_factory=list)
    name: str = ""

    def altitude(self, item: MissionItem) -> float:
        if item.frame in GLOBAL_FRAMES:
            return item.alt
        if item.frame in TERRAIN_FRAMES:
            logger.warning(f"{self.name} item {item.seq}: terrain-relative altitude taken as relative to home")
        elif item.frame not in RELATIVE_FRAMES:
            logger.warning(f"{self.name} item {item.seq}: frame {item.frame} taken as relative to home")
        return float(self.home.alt[0]) + item.alt

    def _expand(self, max_repeats: int) -> list[MissionItem]:
        """The items in flying order, with DO_JUMPs unrolled."""
        items = {it.seq: it for it in self.items}
        seqs = sorted(s for s in items if s > 0)
        out, counts = [], {}
        i, steps = 0, 0
        while i < len(seqs):
            it = items[seqs[i]]
            steps += 1
            if steps > 100000:
                raise ValueError(f"{self.name}: the DO_JUMPs do not end")
            if it.command == DO_JUMP:
                target, repeats = int(it.params[0]), int(it.params[1])
                if repeats < 0:
                    logger.warning(f"{self.name} item {it.seq}: DO_JUMP repeats for ever, flown {max_repeats} times")
                    repeats = max_repeats
                done = counts.get(it.seq, 0)
                if target not in seqs:
                    logger.warning(f"{self.name} item {it.seq}: DO_JUMP to item {target}, which is not in the mission, skipped")
                elif done < repeats:
                    counts[it.seq] = done + 1
                    i = seqs.index(target)
                    continue
                i += 1
                continue
            out.append(it)
            i += 1
        return out

    def legs(self, wp_loiter_rad: float = 60.0, rtl_altitude: float = 100.0, max_repeats: int = 10,
             scripts: dict | None = None) -> list[Leg]:  # fmt: skip
        """The legs, in flying order. rtl_altitude is above home (RTL_ALTITUDE).
        scripts maps a NAV_SCRIPT_TIME command to a function (item, (x, y),
        altitude AMSL, home altitude) -> Pattern (e.g. circles_script); items
        without one are skipped."""
        home_alt = float(self.home.alt[0])
        out: list[Leg] = []
        last_alt = home_alt
        for it in self._expand(max_repeats):
            p1, p2, p3, _ = it.params
            here = (it.lat, it.lon) != (0, 0)
            xy = local(g.GPS(it.lat, it.lon, home_alt), self.home) if here else None
            alt = self.altitude(it) if it.alt != 0 or it.frame in GLOBAL_FRAMES else last_alt
            c = it.command
            if c == TAKEOFF:
                out.append(Takeoff(alt, it.seq))
            elif c == WAYPOINT:
                xy = xy if here else self._last_xy(out)  # 0, 0 is where the aircraft is, as in ArduPlane
                out.append(Goto(*xy, alt, it.seq))
                if p1 > 0:
                    out.append(Loiter(*xy, alt, wp_loiter_rad, time=p1, item=it.seq))
            elif c in (LOITER_UNLIM, LOITER_TURNS, LOITER_TIME, LOITER_TO_ALT):
                r = p2 if c == LOITER_TO_ALT else p3
                r = r if r != 0 else wp_loiter_rad
                xy = xy if here else self._last_xy(out)
                kw = dict(turns=p1) if c == LOITER_TURNS else dict(time=p1) if c == LOITER_TIME else {}
                out.append(Loiter(*xy, alt, r, to_alt=c == LOITER_TO_ALT, item=it.seq, **kw))
            elif c == RTL:
                out.append(Goto(0.0, 0.0, home_alt + rtl_altitude, it.seq))
                out.append(Land(0.0, 0.0, it.seq))
                break
            elif c == LAND:
                out.append(Land(*(xy if here else self._last_xy(out)), it.seq))
                break
            elif c == DO_CHANGE_SPEED:
                if int(p1) == 0 and (p2 > 0 or p2 == -2):  # -2: ArduPlane's "back to the default"
                    out.append(SetSpeed(p2 if p2 > 0 else None, it.seq))
                elif int(p1) == 1:
                    logger.warning(f"{self.name} item {it.seq}: a ground speed only sets ArduPlane's minimum ground speed, "
                                   "not the airspeed flown: skipped")  # fmt: skip
            elif c == DO_LAND_START:
                pass
            elif c == NAV_SCRIPT_TIME and int(p1) in (scripts or {}):
                pat = scripts[int(p1)](it, self._last_xy(out), last_alt, home_alt)
                out.append(replace(pat, item=it.seq))
                alt = (pat.height_min + pat.height_max) / 2
            else:
                logger.warning(f"{self.name} item {it.seq}: command {c} is not simulated, skipped")
                continue
            if c not in (DO_CHANGE_SPEED, DO_LAND_START):
                last_alt = alt
        return out

    @staticmethod
    def _last_xy(legs) -> tuple[float, float]:
        for leg in reversed(legs):
            if hasattr(leg, "x"):
                return leg.x, leg.y
        return 0.0, 0.0

    def to_waypoints(self, path: Path | str) -> Path:
        """Write the mission as a Mission Planner .waypoints file."""
        path = Path(path)
        lines = ["QGC WPL 110"]
        home = MissionItem(0, WAYPOINT, 0, (0, 0, 0, 0), float(self.home.lat[0]), float(self.home.long[0]),
                           float(self.home.alt[0]))  # fmt: skip
        for it in [home] + [i for i in self.items if i.seq > 0]:
            vals = [it.seq, int(it.seq == 0), it.frame, it.command, *it.params, it.lat, it.lon, it.alt, 1]
            lines.append("\t".join(f"{v:.8f}" if isinstance(v, float) else str(v) for v in vals))
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        return path


def mission_from_log(log) -> Mission:
    """The mission uploaded in a FlightLog (its CMD messages, last upload kept)."""
    cmd = log.mission
    if len(cmd) == 0:
        raise ValueError(f"{log.path.name}: no mission in the log")
    items = [MissionItem(int(r.CNum), int(r.CId), int(r.Frame), (r.Prm1, r.Prm2, r.Prm3, r.Prm4), float(r.Lat),
                         float(r.Lng), float(r.Alt)) for r in cmd.itertuples()]  # fmt: skip
    home = items[0]
    return Mission(g.GPS(home.lat, home.lon, home.alt), items, log.path.stem)


def read_waypoints(path: Path | str) -> Mission:
    """A Mission Planner .waypoints (QGC WPL 110) file."""
    path = Path(path)
    lines = [ln.strip() for ln in path.read_text(encoding="utf-8").splitlines() if ln.strip()]
    if not lines or not lines[0].startswith("QGC WPL"):
        raise ValueError(f"{path.name}: not a QGC WPL waypoints file")
    items = []
    for ln in lines[1:]:
        f = ln.split()
        if len(f) < 12:
            raise ValueError(f"{path.name}: item line has {len(f)} fields, need 12: {ln}")
        items.append(MissionItem(int(f[0]), int(f[3]), int(f[2]), tuple(float(v) for v in f[4:8]),
                                 float(f[8]), float(f[9]), float(f[10])))  # fmt: skip
    home = next((i for i in items if i.seq == 0), None)
    if home is None:
        raise ValueError(f"{path.name}: no home (item 0)")
    return Mission(g.GPS(home.lat, home.lon, home.alt), items, path.stem)
