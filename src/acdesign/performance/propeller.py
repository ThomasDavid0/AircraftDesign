"""Propeller models.

Each propeller gives the shaft power, rpm and efficiency for a thrust at an
airspeed and atmosphere (`operate`). The power band is taken at an `end`:
"likely", "low" (the least power: the efficient end of the range) or "high".

- `MomentumPropeller`: for preliminary design, when the prop is not known.
  Momentum theory for a disk of the prop's diameter, times a profile
  efficiency. It assumes the prop is matched to each operating point, so it is
  optimistic off-design.
- `PitchPropeller`: also for a prop known only by its diameter and pitch, but
  with the blade drag kept apart from the ideal power, so it shows the loss of
  a prop that is too lightly loaded (MACE0's in level flight).
- `TablePropeller`: a named prop from Ct and Cp tables against J at several
  rpm (APC's published files), with the Reynolds number matched at altitude.
- `Propeller` and `ConstantPropeller`: a fixed efficiency and rpm, for early
  sizing and BUDDI.
"""

from dataclasses import dataclass, field
from importlib.resources import files

import numpy as np
import pandas as pd
from loguru import logger
from scipy.optimize import brentq

from acdesign.atmosphere import Atmosphere

ENDS = ("likely", "low", "high")
INCH = 25.4 / 1000
_SEA_LEVEL = Atmosphere.alt(0)


def getresource(name: str):
    return files("acdesign.data") / name


def end_index(end: str) -> int:
    """Index into a (low, likely, high) efficiency tuple for a power end:
    the "low" power end takes the high efficiency."""
    if end not in ENDS:
        raise ValueError(f"end must be one of {ENDS}, not {end!r}")
    return {"low": 2, "likely": 1, "high": 0}[end]


def _point(thrust, airspeed, shaft_power, rpm, J=np.nan, in_range=True) -> dict:
    """The arrays every propeller returns from operate."""
    thrust, airspeed, shaft_power, rpm = np.broadcast_arrays(
        *(np.asarray(x, dtype=float) for x in (thrust, airspeed, shaft_power, rpm))
    )
    omega = 2 * np.pi * rpm / 60
    with np.errstate(divide="ignore", invalid="ignore"):
        torque = np.where(omega > 0, shaft_power / omega, np.nan)
        eta = np.where(shaft_power > 0, thrust * airspeed / shaft_power, np.nan)
    return dict(
        shaft_power=shaft_power,
        rpm=rpm,
        torque=torque,
        eta_prop=eta,
        J=np.broadcast_to(np.asarray(J, dtype=float), thrust.shape).copy(),
        prop_in_range=np.broadcast_to(np.asarray(in_range, dtype=bool), thrust.shape).copy(),
    )


class Propeller:
    """Ideal propeller at 3000 rpm: shaft power equals thrust power."""

    def calculate(self, thrust, airspeed, rho):
        """Return (rpm, torque) for the thrust at this airspeed and density."""
        return 3000, thrust * airspeed / (2 * np.pi * 3000 / 60)

    def operate(self, thrust, airspeed, atm: Atmosphere, end: str = "likely") -> dict:
        end_index(end)
        thrust, airspeed = np.asarray(thrust, float), np.asarray(airspeed, float)
        rpm, torque = self.calculate(thrust, airspeed, atm.rho)
        return _point(thrust, airspeed, np.asarray(torque) * 2 * np.pi * np.asarray(rpm) / 60, rpm)


class ConstantPropeller(Propeller):
    """A fixed efficiency (factor) at a fixed rpm."""

    def __init__(self, factor, rpm=2000):
        self.factor = factor
        self.rpm = rpm

    def calculate(self, thrust, airspeed, rho):
        return self.rpm, thrust * airspeed / (self.factor * 2 * np.pi * self.rpm / 60)


@dataclass
class MomentumPropeller(Propeller):
    """Preliminary-design propeller: momentum theory times a profile efficiency.

    The ideal (actuator disk) induced velocity at the disk, v_i, solves
    T = 2 rho A v_i (V + v_i), and the shaft power is T (V + v_i) / k, where k
    is the profile efficiency (blade drag, swirl, tip and hub losses). This
    puts the disk-loading penalty in the climb and makes diameter count. It
    has no pitch in the efficiency: it assumes the prop is matched to each
    point, so off-design it is optimistic.

    k is (low, likely, high), used at the "high", "likely" and "low" power
    ends. The defaults come from APC's 12x6E, 16x10E and 21x13E tables at sea
    level and 6000 m, 11-30 m/s, 4-25 N: k is 0.79 at the median and 0.84 at
    the 90th percentile. The low end, 0.68, is the 10th percentile (an
    underloaded prop) and also the median times 0.85, the allowance for APC's
    tables being computed rather than measured (docs/plans/propulsion-model.md).

    If pitch is given, the rpm is estimated from the blade angle at 75% radius:
    the section there runs blade_alpha (deg) below the geometric pitch angle,
    in the inflow V + v_i. blade_alpha = 2 deg is the least-squares fit to the
    same APC points; the rpm is within 15% rms of the tables, 40% at worst
    (light loads). Without pitch the rpm and torque are NaN, and only a motor
    model that needs no rpm (FactorMotor) can be used.
    """

    diameter: float  # m
    pitch: float | None = None  # m
    profile_efficiency: tuple[float, float, float] = (0.68, 0.80, 0.84)
    blade_alpha: float = 2.0  # deg

    @property
    def area(self) -> float:
        return np.pi * self.diameter**2 / 4

    def induced_velocity(self, thrust, airspeed, rho):
        thrust = np.clip(np.asarray(thrust, float), 0, None)
        V = np.asarray(airspeed, float)
        return (-V + np.sqrt(V**2 + 2 * thrust / (rho * self.area))) / 2

    def operate(self, thrust, airspeed, atm: Atmosphere, end: str = "likely") -> dict:
        k = self.profile_efficiency[end_index(end)]
        thrust = np.clip(np.asarray(thrust, float), 0, None)
        V = np.asarray(airspeed, float)
        vi = self.induced_velocity(thrust, V, atm.rho)
        shaft_power = thrust * (V + vi) / k
        if self.pitch is None:
            rpm = np.full(np.broadcast(thrust, V).shape, np.nan)
        else:
            r75 = 0.75 * np.pi * self.diameter
            beta = np.arctan(self.pitch / r75)
            rpm = 60 * (V + vi) / (r75 * np.tan(beta - np.radians(self.blade_alpha)))
        with np.errstate(divide="ignore", invalid="ignore"):
            J = V / (rpm / 60 * self.diameter)
        return _point(thrust, V, shaft_power, rpm, J)


# Fixed-pitch prop constants: least-squares fits to UIUC's wind-tunnel tests of 48 Aero-Naut CAM
# folding and APC Thin Electric props, 10-19 in, pitch / D 0.36-0.8 (UIUC Propeller Data Site;
# docs/review_scripts/prop_light_load.py). Ct = CT_SLOPE (J0 - J) with
# J0 = J0_PER_PITCH pitch / D + J0_CAMBER, and the blade drag's power coefficient is
# BLADE_CP (rho n D^2 / mu / 1e5)^BLADE_RE_EXPONENT.
CT_SLOPE = 0.184
J0_PER_PITCH = 1.013
J0_CAMBER = 0.140
BLADE_CP = 0.0211
BLADE_RE_EXPONENT = -0.775
PITCH_PROP_LOADING = (0.015, 2.2)  # T / (rho V^2 D^2) covered by the fit
PITCH_PROP_RE = (2.2e5, 14.3e5)  # rho n D^2 / mu covered by the fit


def pitch_prop_rps(thrust, airspeed, rho, diameter, pitch):
    """Revolutions per second of a fixed-pitch prop giving the thrust, from a
    thrust coefficient linear in J."""
    a = CT_SLOPE * (J0_PER_PITCH * pitch / diameter + J0_CAMBER)
    b = CT_SLOPE * airspeed / diameter
    return (b + np.sqrt(b**2 + 4 * a * thrust / (rho * diameter**4))) / (2 * a)


def pitch_prop_power(thrust, airspeed, rho, mu, diameter, pitch):
    """Shaft power (W) of a fixed-pitch prop: the ideal power T (V + v_i) plus
    the drag of its blades at the rpm the thrust needs."""
    n = pitch_prop_rps(thrust, airspeed, rho, diameter, pitch)
    vi = (-airspeed + np.sqrt(airspeed**2 + 8 * thrust / (rho * np.pi * diameter**2))) / 2
    # cp rho n^3 D^5, with the powers of n together so that n = 0 gives 0
    cp_per_n = BLADE_CP * (rho * diameter**2 / mu / 1e5) ** BLADE_RE_EXPONENT
    return thrust * (airspeed + vi) + cp_per_n * rho * n ** (3 + BLADE_RE_EXPONENT) * diameter**5


@dataclass
class PitchPropeller(Propeller):
    """A fixed-pitch propeller known only by its diameter and pitch.

    Shaft power is the momentum-theory ideal power plus the drag of the blades.
    The blade drag goes with rpm cubed whatever the thrust, so the efficiency
    falls when the prop is lightly loaded for its size, which MomentumPropeller
    (a fixed fraction of the ideal) leaves out. Its constants are fitted to
    UIUC's wind-tunnel tests of 48 props: the power is within 7% rms and the rpm
    within 4% rms, and a prop left out of the fit is within 7% rms.

    efficiency_factor is (low, likely, high), used at the "high", "likely" and
    "low" power ends: the 10th and 90th percentiles of the props left out of the
    fit. Points outside the loading or blade Re of the tests are still
    calculated, with prop_in_range False. Pitch / D of 0.36 to 0.8 is covered;
    outside that it is an extrapolation.
    """

    diameter: float  # m
    pitch: float  # m
    efficiency_factor: tuple[float, float, float] = (0.91, 1.0, 1.06)

    def operate(self, thrust, airspeed, atm: Atmosphere, end: str = "likely") -> dict:
        factor = self.efficiency_factor[end_index(end)]
        thrust = np.clip(np.asarray(thrust, float), 0, None)
        V = np.asarray(airspeed, float)
        n = pitch_prop_rps(thrust, V, atm.rho, self.diameter, self.pitch)
        power = pitch_prop_power(thrust, V, atm.rho, atm.mu, self.diameter, self.pitch) / factor
        with np.errstate(divide="ignore", invalid="ignore"):
            J = V / (n * self.diameter)
            loading = thrust / (atm.rho * V**2 * self.diameter**2)
        re = atm.rho * n * self.diameter**2 / atm.mu
        in_range = (loading >= PITCH_PROP_LOADING[0]) & (loading <= PITCH_PROP_LOADING[1])
        in_range &= (re >= PITCH_PROP_RE[0]) & (re <= PITCH_PROP_RE[1])
        return _point(thrust, V, power, 60 * n, J, in_range)


@dataclass
class TablePropeller(Propeller):
    """A named propeller from Ct and Cp tables against J, one table per rpm.

    The tables are at sea level, so each rpm stands for a blade Reynolds
    number. At altitude the coefficients are taken at the sea-level rpm with
    the same Re, rpm * (rho / mu) / (rho0 / mu0): linear in J within a table
    and linear in log(rpm) between tables. Tip Mach is not matched.

    efficiency_factor is (low, likely, high), used at the "high", "likely" and
    "low" power ends; Cp is divided by it. APC's tables are their own
    blade-element results, not measurements, so the default low end is 0.85: a
    placeholder until the tables are compared with measured data
    (docs/plans/propulsion-model.md).

    Points whose J or equivalent rpm is outside the tables give NaN and
    prop_in_range False, with a warning.
    """

    name: str
    diameter: float  # m
    data: pd.DataFrame = field(repr=False)
    efficiency_factor: tuple[float, float, float] = (0.85, 1.0, 1.0)

    def __post_init__(self):
        self.rpms = np.array(sorted(self.data.rpm.unique()), dtype=float)
        self._tables = [
            self.data.loc[self.data.rpm == r].sort_values("J")[["J", "Ct", "Cp"]].to_numpy()
            for r in self.rpms
        ]

    @staticmethod
    def load(name: str, diameter: float | None = None, **kwargs) -> "TablePropeller":
        """An APC table from package data, e.g. load("16x10E"). The diameter is
        taken from the name (inches) unless given."""
        data = pd.read_csv(getresource(f"propellers/apc_{name}.csv"), comment="#")
        if diameter is None:
            diameter = float(name.split("x")[0]) * INCH
        return TablePropeller(name, diameter, data, **kwargs)

    def _table_coefficients(self, i: int, J: float, zero_beyond: bool):
        t = self._tables[i]
        if J < t[0, 0] or J > t[-1, 0]:
            if zero_beyond and J > t[-1, 0]:
                return 0.0, np.nan
            return np.nan, np.nan
        return np.interp(J, t[:, 0], t[:, 1]), np.interp(J, t[:, 0], t[:, 2])

    def coefficients(self, J: float, rpm_eq: float, zero_beyond: bool = False):
        """Ct and Cp at advance ratio J and sea-level-equivalent rpm. With
        zero_beyond, Ct past a table's last J (where thrust has fallen to zero)
        is 0 rather than NaN, for the root find."""
        if not self.rpms[0] <= rpm_eq <= self.rpms[-1]:
            return np.nan, np.nan
        i = min(np.searchsorted(self.rpms, rpm_eq, side="right") - 1, len(self.rpms) - 2)
        w = np.log(rpm_eq / self.rpms[i]) / np.log(self.rpms[i + 1] / self.rpms[i])
        ct0, cp0 = self._table_coefficients(i, J, zero_beyond)
        ct1, cp1 = self._table_coefficients(i + 1, J, zero_beyond)
        return ct0 + w * (ct1 - ct0), cp0 + w * (cp1 - cp0)

    def rpm_scale(self, atm: Atmosphere) -> float:
        """Sea-level-equivalent rpm per actual rpm, matching blade Re."""
        return (atm.rho / atm.mu) / (_SEA_LEVEL.rho / _SEA_LEVEL.mu)

    def _solve(self, thrust: float, V: float, atm: Atmosphere):
        """rpm, Ct, Cp, J for the thrust, or NaNs outside the tables."""
        D, rho, scale = self.diameter, atm.rho, self.rpm_scale(atm)

        def excess(n):
            ct, _ = self.coefficients(V / (n * D), n * 60 * scale, zero_beyond=True)
            return ct * rho * n**2 * D**4 - thrust

        n_lo = self.rpms[0] / 60 / scale * (1 + 1e-9)
        n_hi = self.rpms[-1] / 60 / scale * (1 - 1e-9)
        f_lo, f_hi = excess(n_lo), excess(n_hi)
        if not (np.isfinite(f_lo) and np.isfinite(f_hi)) or f_lo > 0 or f_hi < 0:
            return np.nan, np.nan, np.nan, np.nan
        n = brentq(excess, n_lo, n_hi, xtol=1e-6)
        J = V / (n * D)
        ct, cp = self.coefficients(J, n * 60 * scale)
        return n * 60, ct, cp, J

    def operate(self, thrust, airspeed, atm: Atmosphere, end: str = "likely") -> dict:
        factor = self.efficiency_factor[end_index(end)]
        thrust, V = np.broadcast_arrays(
            np.clip(np.atleast_1d(np.asarray(thrust, float)), 0, None),
            np.atleast_1d(np.asarray(airspeed, float)),
        )
        rpm, J, shaft_power = (np.full(thrust.shape, np.nan) for _ in range(3))
        for idx in np.ndindex(thrust.shape):
            if not (np.isfinite(thrust[idx]) and np.isfinite(V[idx])):
                continue
            r, ct, cp, j = self._solve(thrust[idx], V[idx], atm)
            rpm[idx], J[idx] = r, j
            shaft_power[idx] = cp / factor * atm.rho * (r / 60) ** 3 * self.diameter**5
        in_range = np.isfinite(shaft_power)
        bad = ~in_range & np.isfinite(thrust) & np.isfinite(V)
        if bad.any():
            logger.warning(
                f"{self.name}: {bad.sum()} point(s) outside the prop tables "
                f"(thrust {thrust[bad].round(1).tolist()} N at {V[bad].round(1).tolist()} m/s)"
            )
        return _point(thrust, V, shaft_power, rpm, J, in_range)
