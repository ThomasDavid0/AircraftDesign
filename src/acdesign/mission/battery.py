"""The battery: capacity, state of charge, voltage against charge and current,
and the reserve to land with.

A pack of `cells` in series with `capacity` (Ah, all parallel strings together)
and an internal resistance: its voltage is the open-circuit voltage at the state
of charge less the current times the resistance. For a battery power P (W,
positive discharging) the current solves P = (V_oc - I R) I, which has no
solution above V_oc^2 / 4R: the pack can't deliver that power. Charging (P < 0)
goes in at `charge_efficiency`, and stops at full charge (the rest of the solar
power is lost).

The open-circuit curve is per cell against state of charge. LIPO and LI_ION are
typical curves, not measured on our packs; `fit_resistance` gets the pack's
resistance from a log. Cold reduces the capacity and raises the resistance;
there is no data for our packs yet, so it is left out.
"""

from dataclasses import dataclass, field

import numpy as np
import pandas as pd

# Open-circuit volts per cell against state of charge (typical, rested cells)
LIPO = (
    np.array([0.0, 0.05, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0]),
    np.array([3.27, 3.50, 3.61, 3.69, 3.73, 3.77, 3.80, 3.84, 3.90, 3.98, 4.07, 4.20]),
)
LI_ION = (
    np.array([0.0, 0.05, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0]),
    np.array([2.80, 3.15, 3.30, 3.45, 3.55, 3.62, 3.68, 3.76, 3.86, 3.95, 4.06, 4.20]),
)


@dataclass
class Battery:
    cells: int  # in series
    capacity: float  # Ah
    resistance: float = 0.05  # ohm, the pack's
    ocv: tuple[np.ndarray, np.ndarray] = field(default_factory=lambda: LIPO)
    reserve: float = 0.2  # state of charge to land with
    charge_efficiency: float = 0.95
    name: str = ""

    def open_circuit(self, soc) -> np.ndarray:
        """Pack open-circuit voltage (V) at state of charge soc (0-1)."""
        return self.cells * np.interp(np.clip(soc, 0, 1), *self.ocv)

    def voltage(self, soc, current) -> np.ndarray:
        return self.open_circuit(soc) - np.asarray(current, float) * self.resistance

    def max_power(self, soc) -> np.ndarray:
        """The most the pack can deliver (W), at half the open-circuit voltage."""
        return self.open_circuit(soc) ** 2 / (4 * self.resistance)

    def current(self, power, soc) -> tuple[np.ndarray, np.ndarray]:
        """Current (A, positive discharging) for a battery power (W), and
        whether the pack can deliver it (at most max_power)."""
        P = np.asarray(power, float)
        v = self.open_circuit(soc)
        disc = v**2 - 4 * self.resistance * P
        ok = disc >= 0
        return (v - np.sqrt(np.clip(disc, 0, None))) / (2 * self.resistance), ok

    @property
    def energy(self) -> float:
        """Energy from full to empty at low current (Wh)."""
        s = np.linspace(0, 1, 201)
        return float(np.trapezoid(self.open_circuit(s), s) * self.capacity)

    def energy_between(self, soc_low, soc_high) -> np.ndarray:
        """Energy (Wh) between two states of charge, at low current."""
        s = np.linspace(0, 1, 201)
        cum = np.r_[0, np.cumsum(np.diff(s) * (self.open_circuit(s[1:]) + self.open_circuit(s[:-1])) / 2)]
        return (np.interp(soc_high, s, cum) - np.interp(soc_low, s, cum)) * self.capacity

    def step(self, soc, power, dt) -> dict:
        """Draw `power` (W, negative charging) for dt seconds from state of
        charge soc. Returns the new soc, current, voltage, the energy out of the
        pack (Wh, negative when charging), the power that could not be stored
        (W, charging a full pack) and whether the power could be delivered."""
        soc = np.asarray(soc, float)
        P = np.asarray(power, float)
        I, ok = self.current(P, soc)
        I = np.where(ok, I, self.open_circuit(soc) / (2 * self.resistance))  # flat out
        V = self.voltage(soc, I)
        dq = np.where(I < 0, I * self.charge_efficiency, I) * dt / 3600  # Ah out of the pack
        room = (soc - 1) * self.capacity  # Ah that can still go in (<= 0)
        stored = np.where(dq < room, room / np.where(dq < 0, dq, -1.0), 1.0)  # fraction of the charge taken
        new = np.minimum(soc - stored * dq / self.capacity, 1.0)
        delivered = np.where(ok, P, V * I)
        return dict(
            soc=new,
            current=I,
            voltage=V,
            energy=stored * delivered * dt / 3600,
            spilled=-(1 - stored) * delivered,
            ok=ok,
        )

    def soc_from_voltage(self, voltage) -> np.ndarray:
        """State of charge from a rested (open-circuit) pack voltage."""
        return np.interp(np.asarray(voltage, float) / self.cells, self.ocv[1], self.ocv[0])


def fit_resistance(state: pd.DataFrame, chunk: float = 60.0, min_spread: float = 3.0) -> dict:
    """The pack resistance (ohm) from a flight_state's voltage and current.

    Within each `chunk` seconds the open-circuit voltage hardly changes, so the
    voltage falls with the current along -R. Chunks whose current spans less
    than min_spread (A) are left out. Returns the resistance, its spread across
    chunks and the number of chunks.
    """
    d = state.dropna(subset=["voltage", "current"])
    k = ((d.t - d.t.min()) // chunk).astype(int)
    slopes = []
    for _, c in d.groupby(k):
        if c.current.max() - c.current.min() < min_spread:
            continue
        slopes.append(-np.polyfit(c.current, c.voltage, 1)[0])
    if not slopes:
        raise ValueError("no stretch of the log has enough change of current to fit the resistance")
    s = np.array(slopes)
    return dict(resistance=float(np.median(s)), iqr=tuple(np.percentile(s, [25, 75])), n=len(s))
