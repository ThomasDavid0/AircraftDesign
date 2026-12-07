"""Motors, batteries and the propulsion system that joins prop and motor.

A motor turns the prop's rpm, torque and shaft power into electrical power
(`operate`), at an end of its range like the props ("likely", "low" power or
"high" power):

- `FactorMotor`: a fixed efficiency, for preliminary design when the motor is
  not known. It needs no rpm, so it works with a MomentumPropeller without
  pitch.
- `DCMotor`: the first-order brushed/brushless DC model from Kv, Rm and I0,
  which flags rpm the pack voltage can't reach and current over the limit.
"""

from dataclasses import dataclass

import numpy as np
import numpy.typing as npt
import pandas as pd
from scipy.interpolate import interp1d

from acdesign.atmosphere import Atmosphere

from .propeller import Propeller, end_index


@dataclass
class Battery:
    capacity: float  # A s
    v0: float  # V
    n: float  # Peukert exponent
    usable: float = 0.85  # fraction of capacity used in endurance

    @staticmethod
    def lipo(cells, Ah):
        return Battery(Ah * 60 * 60, cells * 4.0, 1.3)

    def endurance(self, preq):
        """Seconds at a constant power draw preq (W), using the usable capacity."""
        return ((self.v0 * self.capacity * self.usable / preq) ** self.n) * 3600 ** (1 - self.n)

    @property
    def Ah(self):
        return self.capacity / (60 * 60)

    @property
    def lipo_cells(self):
        return self.v0 / 4.0


def _motor_point(shaft_power, power, current=np.nan, voltage=np.nan, ok=True) -> dict:
    shaft_power, power = np.broadcast_arrays(np.asarray(shaft_power, float), np.asarray(power, float))
    with np.errstate(divide="ignore", invalid="ignore"):
        eta = np.where(power > 0, shaft_power / power, np.nan)
    shape = power.shape
    return dict(
        power=power,
        eta_motor=eta,
        current=np.broadcast_to(np.asarray(current, float), shape).copy(),
        voltage=np.broadcast_to(np.asarray(voltage, float), shape).copy(),
        motor_ok=np.broadcast_to(np.asarray(ok, bool), shape).copy(),
    )


class Motor:
    """Ideal motor: electrical power equals shaft power."""

    def operate(self, rpm, torque, shaft_power, voltage=None, end: str = "likely") -> dict:
        end_index(end)
        return _motor_point(shaft_power, shaft_power)


@dataclass
class FactorMotor(Motor):
    """A fixed efficiency (motor and ESC together).

    factor_range is (low, likely, high) efficiency, used at the "high",
    "likely" and "low" power ends; by default all three are factor. rpm above
    max_rpm is flagged (motor_ok False), not penalised.
    """

    factor: float = 0.85
    max_rpm: float = np.inf
    factor_range: tuple[float, float, float] | None = None

    def efficiency(self, end: str = "likely") -> float:
        if self.factor_range is None:
            end_index(end)
            return self.factor
        return self.factor_range[end_index(end)]

    def operate(self, rpm, torque, shaft_power, voltage=None, end: str = "likely") -> dict:
        shaft_power = np.asarray(shaft_power, float)
        ok = ~(np.asarray(rpm, float) > self.max_rpm)
        return _motor_point(shaft_power, shaft_power / self.efficiency(end), ok=ok)


@dataclass
class DCMotor(Motor):
    """First-order DC motor with an ESC.

    With Kv in rad/s per volt: I = I0 + Q Kv and V = I Rm + omega / Kv, and the
    electrical power drawn from the pack is V I / esc_efficiency. Rm includes
    the ESC and wiring. I0 is held constant with rpm.

    At the "low" and "high" power ends, Rm and I0 are scaled by 1 -/+
    loss_range. A point is flagged (motor_ok False) if the voltage it needs is
    above the pack voltage under load (the rpm can't be reached) or the
    current is above max_current.
    """

    kv: float  # rpm per volt
    rm: float  # ohm
    i0: float  # A
    esc_efficiency: float = 0.95
    max_current: float = np.inf  # A
    loss_range: float = 0.2

    def operate(self, rpm, torque, shaft_power, voltage=None, end: str = "likely") -> dict:
        f = (1 + self.loss_range, 1.0, 1 - self.loss_range)[end_index(end)]
        kv = self.kv * np.pi / 30
        omega = np.asarray(rpm, float) * np.pi / 30
        current = self.i0 * f + np.asarray(torque, float) * kv
        volts = current * self.rm * f + omega / kv
        power = volts * current / self.esc_efficiency
        with np.errstate(invalid="ignore"):
            ok = np.isfinite(power) & (current <= self.max_current)
            if voltage is not None:
                ok &= volts <= voltage
        return _motor_point(shaft_power, power, current, volts, ok)


@dataclass
class PropulsionSystem:
    """n identical props and motors sharing the thrust. voltage is the pack
    voltage under load (V), used to check the rpm can be reached."""

    propeller: Propeller
    motor: Motor
    n: int = 1
    voltage: float | None = None

    def operate(
        self, atm: Atmosphere, airspeed: npt.ArrayLike, thrust: npt.ArrayLike, end: str = "likely"
    ) -> pd.DataFrame:
        """Electrical power (all motors) and the operating point of each prop
        and motor, with prop_in_range, motor_ok and feasible flags."""
        p = self.propeller.operate(np.asarray(thrust, float) / self.n, airspeed, atm, end)
        m = self.motor.operate(p["rpm"], p["torque"], p["shaft_power"], self.voltage, end)
        df = pd.DataFrame(
            {k: np.atleast_1d(v) for k, v in {**p, **m}.items()}
        )
        df["power"] *= self.n
        df["shaft_power"] *= self.n
        df["feasible"] = df.prop_in_range & df.motor_ok
        return df

    def __call__(
        self, atm: Atmosphere, airspeed: npt.ArrayLike, thrust: npt.ArrayLike, end: str = "likely"
    ) -> np.ndarray:
        """Electrical power (W) for the thrust at the airspeed."""
        return self.operate(atm, airspeed, thrust, end).power.to_numpy()

    def power_band(
        self,
        atm: Atmosphere,
        airspeed: float,
        thrust: float,
        thrust_low: float | None = None,
        thrust_high: float | None = None,
    ) -> dict:
        """Power at one point with its band.

        power_drag_low/high take the thrust at the ends of the drag range with
        the likely propulsion; power_prop_low/high the likely thrust with the
        propulsion at its ends. The two are independent, so power_low/high
        combine their differences from the likely power root-sum-square.
        Also returns the likely operating point (rpm, efficiencies, current,
        voltage) and whether it is feasible.
        """
        likely = self.operate(atm, airspeed, thrust).iloc[0]
        p = likely.power

        def power(t, end="likely"):
            return np.nan if t is None else float(self(atm, airspeed, t, end)[0])

        out = dict(
            power=p,
            power_drag_low=power(thrust_low),
            power_drag_high=power(thrust_high),
            power_prop_low=power(thrust, "low"),
            power_prop_high=power(thrust, "high"),
        )
        down = np.hypot(p - out["power_drag_low"], p - out["power_prop_low"])
        up = np.hypot(out["power_drag_high"] - p, out["power_prop_high"] - p)
        if thrust_low is None:
            down = abs(p - out["power_prop_low"])
        if thrust_high is None:
            up = abs(out["power_prop_high"] - p)
        out.update(
            power_low=p - down,
            power_high=p + up,
            rpm=likely.rpm,
            eta_prop=likely.eta_prop,
            eta_motor=likely.eta_motor,
            current=likely.current,
            voltage=likely.voltage,
            propulsion_feasible=bool(likely.feasible),
        )
        return out


# Efficiency against torque (N m) for the BUDDI motor; the source was not recorded
_BUDDI = np.array([
    [0.0028486974173058677, 0.07876561182546382],
    [0.008567939287711712, 0.11779572442383368],
    [0.03487645189157884, 0.2010867894533448],
    [0.058897267747283544, 0.261442633677628],
    [0.11094236876797703, 0.32109432638596125],
    [0.18357674052213158, 0.366461802627881],
    [0.2453445527225151, 0.38577567277965163],
    [0.3414278161453339, 0.39449373916760355],
    [0.46095997123681687, 0.3974444693296797],
    [0.5793482779542185, 0.38054483294688035],
    [0.680006934873362, 0.3668641749227094],
    [0.7526413066275168, 0.35760961214165266],
    [0.8856136801144534, 0.33407083289418216],
    [0.939660515789789, 0.3298459237984823],
    [1.1464111094049616, 0.28699327439924127],
    [1.2224198338626557, 0.2728700068507589],
    [1.3004629743571083, 0.25707402019091785],
    [1.393997089974832, 0.23858788733136593],
    [1.4895656216293145, 0.21637693665682978],
    [1.5784998327141255, 0.2014891617481731],
    [1.6547945192653404, 0.18450905090640823],
    [1.714045865042745, 0.17292072881534581],
    [1.8243128483041704, 0.1492612378794267],
    [1.906669931238015, 0.12946452097386185],
    [1.9862817780740651, 0.11256488459106251],
    [2.1043269302792424, 0.08890539365514338],
    [2.18531139516419, 0.07031579363406415],
    [2.2999250022471234, 0.0476219962057336],
    [2.3854848606283956, 0.02806670267706579],
    [2.4495403695769413, 0.00875283252529524],
]) * 1.6


class BUDDIMotor(Motor):
    """The BUDDI motor: efficiency read from a table against torque."""

    def __init__(self):
        self.interpolator = interp1d(_BUDDI[:, 0], _BUDDI[:, 1])

    def efficiency(self, torque):
        return self.interpolator(torque)

    def operate(self, rpm, torque, shaft_power, voltage=None, end: str = "likely") -> dict:
        end_index(end)
        shaft_power = np.asarray(shaft_power, float)
        return _motor_point(shaft_power, shaft_power / self.efficiency(torque))
