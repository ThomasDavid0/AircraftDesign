"""A fast performance model of an aircraft, for mission simulation and live use.

`PerformanceModel` answers "what does it take to fly like this": for a true
airspeed, air density, mass, load factor, climb rate and acceleration it gives
the lift and drag coefficients, the drag, the thrust and the battery power,
with flags for leaving the range the model was made from. It has no AVL inside
and works on numpy arrays, so it can be called millions of times.

It is made of two parts, each at the three ends used across the library
("low", "likely" and "high" power):

- a drag polar, CD against CL and Reynolds number: `QuadraticPolar`
  (CD0 + k (CL - CL0)^2, as fitted to flight data) or `TablePolar` (profile and
  induced CD tabulated against CL, as made from the AVL and drag build-up
  sweeps). The profile part can scale with Re as (Re / Re_ref)^n.
- a propulsion map, battery power against thrust, airspeed and density:
  `MomentumPropulsion` (momentum theory and one overall efficiency, as fitted to
  flight data), `PitchPropulsion` (the same with the blade drag of a prop of
  known diameter and pitch kept apart, so it carries over to another prop or
  height better) or `TablePropulsion` (tabulated from a `PropulsionSystem`).

Optionally it has a third part, the solar cells (`SolarArray`, see
performance/solar.py): their area, efficiency at the three ends and their
orientation, so the solar power changes with heading and bank against the sun.

Models are saved to and loaded from JSON (`save`, `load`), with a `source`
saying how they were made. See performance/fit.py for making them.
"""

import json
from abc import ABC, abstractmethod
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np
from scipy.interpolate import RegularGridInterpolator

from acdesign.atmosphere import ISA_LAPSE, ISA_RHO0, ISA_T0, Atmosphere, sutherland_viscosity

from .propeller import pitch_prop_power
from .solar import SolarArray

G = 9.80665
ENDS = ("low", "likely", "high")
_ISA_RHO_EXP = 1 / (9.80665 / (Atmosphere.R * ISA_LAPSE) - 1)  # 0.2349


def isa_temperature_at_density(rho):
    """ISA temperature (K) at the height where the ISA density is rho (troposphere)."""
    return ISA_T0 * (np.asarray(rho, float) / ISA_RHO0) ** _ISA_RHO_EXP


def _in(x, rng) -> np.ndarray:
    lo, hi = rng
    with np.errstate(invalid="ignore"):
        return (x >= lo) & (x <= hi)


def _arr(x) -> list | float:
    return np.asarray(x).tolist()


# --- drag polars ---------------------------------------------------------------------


class Polar(ABC):
    cl_range: tuple[float, float]
    re_range: tuple[float, float]

    @abstractmethod
    def cd(self, cl, re): ...

    def flags(self, cl, re) -> dict:
        return dict(cl_in_range=_in(cl, self.cl_range), re_in_range=_in(re, self.re_range))

    def to_dict(self) -> dict:
        return {"kind": type(self).__name__, **{k: _arr(v) if isinstance(v, np.ndarray) else v for k, v in asdict(self).items()}}


@dataclass
class QuadraticPolar(Polar):
    """CD = CD0 (Re / re_ref)^re_exponent + k (CL - cl0)^2."""

    cd0: float
    k: float
    cl0: float = 0.0
    re_ref: float = 1.0
    re_exponent: float = 0.0
    cl_range: tuple[float, float] = (-np.inf, np.inf)
    re_range: tuple[float, float] = (0.0, np.inf)

    def cd(self, cl, re):
        cl = np.asarray(cl, float)
        scale = (np.asarray(re, float) / self.re_ref) ** self.re_exponent if self.re_exponent else 1.0
        return self.cd0 * scale + self.k * (cl - self.cl0) ** 2


@dataclass
class TablePolar(Polar):
    """CD = profile(CL) (Re / re_ref)^re_exponent + induced(CL), linear in CL
    between the table points and extrapolated linearly outside them (flagged)."""

    cl: np.ndarray
    cd_profile: np.ndarray  # everything but induced drag, at re_ref
    cd_induced: np.ndarray
    re_ref: float
    re_exponent: float = 0.0
    cl_range: tuple[float, float] = (-np.inf, np.inf)
    re_range: tuple[float, float] = (0.0, np.inf)

    def __post_init__(self):
        self.cl, self.cd_profile, self.cd_induced = (np.asarray(a, float) for a in (self.cl, self.cd_profile, self.cd_induced))
        order = np.argsort(self.cl)
        self.cl, self.cd_profile, self.cd_induced = self.cl[order], self.cd_profile[order], self.cd_induced[order]
        if not np.isfinite(self.cl_range[0]):
            self.cl_range = (float(self.cl[0]), float(self.cl[-1]))

    @staticmethod
    def _lin(x, xp, fp):
        y = np.interp(x, xp, fp)
        lo, hi = x < xp[0], x > xp[-1]
        y = np.where(lo, fp[0] + (x - xp[0]) * (fp[1] - fp[0]) / (xp[1] - xp[0]), y)
        return np.where(hi, fp[-1] + (x - xp[-1]) * (fp[-1] - fp[-2]) / (xp[-1] - xp[-2]), y)

    def cd(self, cl, re):
        cl = np.asarray(cl, float)
        scale = (np.asarray(re, float) / self.re_ref) ** self.re_exponent if self.re_exponent else 1.0
        return self._lin(cl, self.cl, self.cd_profile) * scale + self._lin(cl, self.cl, self.cd_induced)


# --- propulsion maps -----------------------------------------------------------------


class PropulsionMap(ABC):
    """Battery power against thrust. idle_power (W) is drawn at zero thrust with
    the motor running; off_power (W) with the motor off (gliding), which is the
    electronics on the propulsion battery alone."""

    idle_power: float
    off_power: float

    @abstractmethod
    def power(self, thrust, airspeed, rho) -> tuple[np.ndarray, np.ndarray]:
        """Battery power (W) and whether the point can be flown."""

    def to_dict(self) -> dict:
        return {"kind": type(self).__name__, **{k: _arr(v) if isinstance(v, np.ndarray) else v for k, v in asdict(self).items()}}


@dataclass
class MomentumPropulsion(PropulsionMap):
    """n_props actuator disks: power = idle + T (V + v_i) / efficiency, with v_i
    the momentum-theory induced velocity. efficiency is overall (prop profile,
    motor, ESC and wiring). Fitted to flight data, idle_power also takes the
    losses that do not scale with thrust power (prop profile drag, ESC). Points
    above max_power can't be flown."""

    n_props: int
    diameter: float  # m
    efficiency: float
    idle_power: float = 0.0
    off_power: float = 0.0
    max_power: float = np.inf

    def power(self, thrust, airspeed, rho):
        T = np.clip(np.asarray(thrust, float), 0, None)
        V = np.asarray(airspeed, float)
        area = self.n_props * np.pi * self.diameter**2 / 4
        vi = (-V + np.sqrt(V**2 + 2 * T / (np.asarray(rho, float) * area))) / 2
        p = self.idle_power + T * (V + vi) / self.efficiency
        return p, p <= self.max_power


@dataclass
class PitchPropulsion(PropulsionMap):
    """n_props fixed-pitch props: power = idle + shaft power / efficiency, with
    the shaft power of propeller.pitch_prop_power (ideal power plus blade drag).
    efficiency is what is left: motor, ESC, wiring and how far the real prop is
    from the generic one. Viscosity is taken at the ISA temperature for the
    density. Points above max_power can't be flown."""

    n_props: int
    diameter: float  # m
    pitch: float  # m
    efficiency: float
    idle_power: float = 0.0
    off_power: float = 0.0
    max_power: float = np.inf

    def power(self, thrust, airspeed, rho):
        T = np.clip(np.asarray(thrust, float), 0, None) / self.n_props
        rho = np.asarray(rho, float)
        mu = sutherland_viscosity(isa_temperature_at_density(rho))
        shaft = self.n_props * pitch_prop_power(T, np.asarray(airspeed, float), rho, mu, self.diameter, self.pitch)
        p = self.idle_power + shaft / self.efficiency
        return p, p <= self.max_power


@dataclass
class PolynomialPropulsion(PropulsionMap):
    """power = idle + c1 T + c2 T^2, independent of airspeed: an empirical map
    for a battery power that follows the thrust but not momentum theory (ArduPilot
    SITL's plane draws 50 A x throttle^2 with thrust in proportion to throttle).
    Points above max_power can't be flown."""

    c1: float
    c2: float
    idle_power: float = 0.0
    off_power: float = 0.0
    max_power: float = np.inf

    def power(self, thrust, airspeed, rho):
        T = np.clip(np.asarray(thrust, float), 0, None)
        p = self.idle_power + self.c1 * T + self.c2 * T**2
        p = np.broadcast_to(p, np.broadcast(T, np.asarray(airspeed), np.asarray(rho)).shape)
        return p, p <= self.max_power


@dataclass
class TablePropulsion(PropulsionMap):
    """Battery power tabulated on a (rho, airspeed, thrust) grid. Points off the
    grid, or flagged infeasible in the table, can't be flown."""

    rho: np.ndarray
    airspeed: np.ndarray
    thrust: np.ndarray
    table: np.ndarray  # W, shape (rho, airspeed, thrust)
    feasible: np.ndarray  # bool, same shape
    idle_power: float = 0.0
    off_power: float = 0.0

    def __post_init__(self):
        for k in ("rho", "airspeed", "thrust", "table"):
            setattr(self, k, np.asarray(getattr(self, k), float))
        self.feasible = np.asarray(self.feasible, bool)
        grid = (self.rho, self.airspeed, self.thrust)
        self._p = RegularGridInterpolator(grid, self.table, bounds_error=False, fill_value=np.nan)
        self._ok = RegularGridInterpolator(grid, self.feasible.astype(float), bounds_error=False, fill_value=0.0)

    def power(self, thrust, airspeed, rho):
        T = np.clip(np.asarray(thrust, float), 0, None)
        pts = np.stack(np.broadcast_arrays(np.asarray(rho, float), np.asarray(airspeed, float), T), axis=-1)
        # the interpolator gives shape (1,) for one point: back to a scalar
        p = self._p(pts).reshape(pts.shape[:-1]) + self.idle_power
        return p, (self._ok(pts).reshape(pts.shape[:-1]) > 0.999) & np.isfinite(p)


_KINDS = {
    c.__name__: c for c in (QuadraticPolar, TablePolar, MomentumPropulsion, PitchPropulsion, PolynomialPropulsion, TablePropulsion)
}


def _from_dict(d: dict):
    d = dict(d)
    cls = _KINDS[d.pop("kind")]
    for k in ("cl_range", "re_range"):
        if k in d:
            d[k] = tuple(d[k])
    return cls(**d)


# --- the model -----------------------------------------------------------------------


@dataclass
class PerformanceModel:
    """Drag polar and propulsion map of one aircraft at the three ends.

    S is the reference area (m^2), chord the reference chord for Reynolds
    numbers (m), cl_max the aircraft CL at which it stalls. solar is the solar
    cells, if it has any.
    """

    name: str
    mass: float  # kg
    S: float
    chord: float
    cl_max: float
    polars: dict[str, Polar]
    propulsion: dict[str, PropulsionMap]
    source: dict = field(default_factory=dict)
    solar: SolarArray | None = None

    def __post_init__(self):
        for part in ("polars", "propulsion"):
            missing = set(ENDS) - set(getattr(self, part))
            if missing:
                raise ValueError(f"{self.name}: {part} has no {', '.join(sorted(missing))} end")

    def operate(
        self,
        airspeed,
        rho,
        temperature=None,
        mass=None,
        load_factor=1.0,
        climb=0.0,
        dVdt=0.0,
        end: str = "likely",
    ) -> dict[str, np.ndarray]:
        """The operating point at a true airspeed (m/s) and density (kg/m^3).

        temperature (K) sets the viscosity; without it the ISA temperature at
        that density is used. climb (m/s) and dVdt (m/s^2) add to the thrust
        through the rate of change of energy. Thrust below zero means the
        aircraft is descending or slowing faster than drag alone would: the
        motor is off and the power is the propulsion's off_power (gliding True).
        """
        V = np.asarray(airspeed, float)
        rho = np.asarray(rho, float)
        m = self.mass if mass is None else np.asarray(mass, float)
        T_air = isa_temperature_at_density(rho) if temperature is None else np.asarray(temperature, float)
        re = rho * V * self.chord / sutherland_viscosity(T_air)
        q = 0.5 * rho * V**2
        with np.errstate(invalid="ignore"):
            gamma = np.arcsin(np.clip(np.asarray(climb, float) / V, -1, 1))
        cl = load_factor * m * G * np.cos(gamma) / (q * self.S)
        polar = self.polars[end]
        cd = polar.cd(cl, re)
        drag = q * self.S * cd
        thrust = drag + m * (G * np.asarray(climb, float) + V * np.asarray(dVdt, float)) / V
        prop = self.propulsion[end]
        power, prop_ok = prop.power(thrust, V, rho)
        gliding = thrust < 0
        power = np.where(gliding, prop.off_power, power)
        out = dict(
            airspeed=V,
            rho=rho,
            re=re,
            cl=cl,
            cd=cd,
            drag=drag,
            thrust=thrust,
            power=power,
            gliding=gliding,
            stall_margin=self.cl_max / cl,
            propulsion_ok=prop_ok | gliding,
            **polar.flags(cl, re),
        )
        out["feasible"] = (out["stall_margin"] > 1) & out["propulsion_ok"]
        shape = np.broadcast_shapes(*(np.shape(v) for v in out.values()))
        # broadcast only what needs it: the simulator calls this every step with scalars
        return {k: v if np.shape(v) == shape else np.broadcast_to(v, shape) for k, v in out.items()}

    def sink_rate(self, airspeed, rho, temperature=None, mass=None, load_factor=1.0, end: str = "likely"):
        """Still-air sink rate (m/s, positive down) in a steady glide, motor off."""
        p = self.operate(airspeed, rho, temperature, mass, load_factor, 0.0, 0.0, end)
        m = self.mass if mass is None else mass
        return p["drag"] * p["airspeed"] / (m * G)

    def solar_power(self, roll, pitch, yaw, sun: dict, end: str = "likely", albedo: float = 0.2):
        """Solar power into the battery (W) at Euler angles (radians, yaw from
        north) with the sun as MissionEnvironment.at gives it (sun_e, sun_n,
        sun_u, dni, dhi, ghi); zero without cells or sun."""
        if self.solar is None or "dni" not in sun:
            return np.zeros(np.broadcast(np.asarray(roll), np.asarray(pitch), np.asarray(yaw)).shape)
        d = np.stack([np.asarray(sun[k], float) for k in ("sun_e", "sun_n", "sun_u")], axis=-1)
        return self.solar.power(roll, pitch, yaw, d, sun["dni"], sun["dhi"], sun["ghi"], albedo, end)

    def stall_speed(self, rho, mass=None, load_factor=1.0):
        m = self.mass if mass is None else mass
        return np.sqrt(2 * load_factor * m * G / (np.asarray(rho, float) * self.S * self.cl_max))

    # --- saving ---

    def to_dict(self) -> dict:
        return dict(
            name=self.name,
            mass=self.mass,
            S=self.S,
            chord=self.chord,
            cl_max=self.cl_max,
            polars={e: p.to_dict() for e, p in self.polars.items()},
            propulsion={e: p.to_dict() for e, p in self.propulsion.items()},
            source=self.source,
            solar=None if self.solar is None else self.solar.to_dict(),
        )

    @staticmethod
    def from_dict(d: dict) -> "PerformanceModel":
        d = dict(d)
        d["polars"] = {e: _from_dict(p) for e, p in d["polars"].items()}
        d["propulsion"] = {e: _from_dict(p) for e, p in d["propulsion"].items()}
        if d.get("solar") is not None:
            d["solar"] = SolarArray.from_dict(d["solar"])
        return PerformanceModel(**d)

    def save(self, path: Path | str) -> Path:
        path = Path(path)
        path.write_text(json.dumps(self.to_dict(), separators=(",", ":"), default=_json_default), encoding="utf-8")
        return path

    @staticmethod
    def load(path: Path | str) -> "PerformanceModel":
        return PerformanceModel.from_dict(json.loads(Path(path).read_text(encoding="utf-8")))


def _json_default(o):
    if isinstance(o, np.generic):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    raise TypeError(f"can't save {type(o)}")
