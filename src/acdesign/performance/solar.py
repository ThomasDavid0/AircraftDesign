"""Solar power from cells on the aircraft, against its attitude and the sun.

A `SolarArray` is groups of cells (`SolarPanel`), each with an area and a normal
in body axes (x forward, y right, z down: a flat upper surface has normal
(0, 0, -1)). The light on a panel is the plane-of-array irradiance with an
isotropic sky:

    POA = DNI cos(AOI) IAM(AOI) + DHI (1 + n_up) / 2 + albedo GHI (1 - n_up) / 2

with AOI the angle between the normal and the sun, n_up the normal's upward
component and IAM the ASHRAE incidence angle modifier 1 - b0 (1 / cos AOI - 1).
The power into the battery is efficiency x POA x area, where efficiency takes
the cells, their curvature on the wing, the MPPT and the wiring together.

So the solar power changes with heading and bank: around a loiter, the cells
face the sun on one side and away from it on the other.

`efficiency` is given at the three ends of the model, named for the battery
power drawn like the rest of the model: the "low" end draws least from the
battery, so it has the highest efficiency.
"""

from dataclasses import asdict, dataclass

import math

import numpy as np

ENDS = ("low", "likely", "high")


@dataclass
class SolarPanel:
    area: float  # m^2
    normal: tuple[float, float, float] = (0.0, 0.0, -1.0)  # body axes
    name: str = ""


def body_to_enu(roll, pitch, yaw, v) -> np.ndarray:
    """A body-axis vector v (x forward, y right, z down) in east, north, up
    axes, for Euler angles (radians, yaw clockwise from north), shape (..., 3)."""
    r, p, y = np.broadcast_arrays(*(np.asarray(a, float) for a in (roll, pitch, yaw)))
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    x, yb, z = v
    n = cp * cy * x + (sr * sp * cy - cr * sy) * yb + (cr * sp * cy + sr * sy) * z
    e = cp * sy * x + (sr * sp * sy + cr * cy) * yb + (cr * sp * sy - sr * cy) * z
    d = -sp * x + sr * cp * yb + cr * cp * z
    return np.stack([e, n, -d], axis=-1)


@dataclass
class SolarArray:
    panels: list[SolarPanel]
    efficiency: dict[str, float]  # at the ends; see the module docstring
    iam_b0: float = 0.05
    source: str = ""
    max_power: float = np.inf  # W, the MPPT's limit

    def __post_init__(self):
        self.panels = [p if isinstance(p, SolarPanel) else SolarPanel(**p) for p in self.panels]
        self.panels = [SolarPanel(p.area, tuple(float(c) for c in p.normal), p.name) for p in self.panels]
        missing = set(ENDS) - set(self.efficiency)
        if missing:
            raise ValueError(f"solar efficiency has no {', '.join(sorted(missing))} end")
        if not self.efficiency["low"] >= self.efficiency["likely"] >= self.efficiency["high"]:
            raise ValueError("solar efficiency must fall from the low to the high (battery power) end")

    @property
    def area(self) -> float:
        return sum(p.area for p in self.panels)

    @staticmethod
    def flat(area: float, efficiency: dict[str, float], **kwargs) -> "SolarArray":
        return SolarArray([SolarPanel(area)], efficiency, **kwargs)

    @staticmethod
    def from_solar_wing(solar_wing, efficiency: dict[str, float], **kwargs) -> "SolarArray":
        """The cells of a `SolarWing` (both halves), grouped by wing panel with
        each panel's dihedral. Incidence and twist are left out (a few degrees)."""
        from acdesign.solar_wing import SolarWing, pw

        wing = solar_wing.wing
        cells = SolarWing.place_panels(
            wing, solar_wing.flap_w, solar_wing.aileron_w, solar_wing.gap, solar_wing.chord_gap
        )
        counts = {}
        for _, y in cells:
            i = int(wing.get_panel(y + pw / 2, from_distance=True)[0])
            counts[i] = counts.get(i, 0) + 1
        panels = []
        for i, n in sorted(counts.items()):
            d = wing.panels[i].dihedral
            for side, s in (("right", 1), ("left", -1)):
                panels.append(SolarPanel(n * pw**2, (0.0, -s * np.sin(d), -np.cos(d)), f"{wing.name} {i} {side}"))
        return SolarArray(panels, efficiency, **kwargs)

    def irradiance(self, normal_enu, sun, dni, dhi, ghi, albedo=0.2) -> np.ndarray:
        """Plane-of-array irradiance (W/m^2) on surfaces with these normals."""
        cos_aoi = np.sum(normal_enu * sun, axis=-1)
        with np.errstate(divide="ignore"):
            iam = np.clip(1 - self.iam_b0 * (1 / np.clip(cos_aoi, 1e-6, None) - 1), 0, 1)
        beam = dni * np.clip(cos_aoi, 0, None) * iam
        up = normal_enu[..., 2]
        return beam + dhi * (1 + up) / 2 + albedo * ghi * (1 - up) / 2

    def power(self, roll, pitch, yaw, sun, dni, dhi, ghi, albedo=0.2, end: str = "likely") -> np.ndarray:
        """Solar power into the battery (W) at Euler angles (radians) and the
        sun's direction (..., 3, east north up) and irradiance (W/m^2)."""
        if all(np.ndim(v) == 0 for v in (roll, pitch, yaw, dni, dhi, ghi)) and np.shape(sun) == (3,):
            return self._power_scalar(float(roll), float(pitch), float(yaw), [float(v) for v in sun], float(dni),
                                      float(dhi), float(ghi), albedo, end)  # fmt: skip
        sun = np.asarray(sun, float)
        total = 0.0
        for p in self.panels:
            n = body_to_enu(roll, pitch, yaw, p.normal)
            total = total + p.area * self.irradiance(n, sun, dni, dhi, ghi, albedo)
        return np.clip(self.efficiency[end] * total, 0, self.max_power)

    def _power_scalar(self, roll, pitch, yaw, sun, dni, dhi, ghi, albedo, end) -> float:
        """power() for one attitude and sun, in plain Python (the simulator's every step)."""
        cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw),
                                  math.sin(yaw))  # fmt: skip
        total = 0.0
        for p in self.panels:
            x, yb, z = p.normal
            n = cp * cy * x + (sr * sp * cy - cr * sy) * yb + (cr * sp * cy + sr * sy) * z
            e = cp * sy * x + (sr * sp * sy + cr * cy) * yb + (cr * sp * sy - sr * cy) * z
            up = sp * x - sr * cp * yb - cr * cp * z
            cos_aoi = e * sun[0] + n * sun[1] + up * sun[2]
            iam = min(max(1 - self.iam_b0 * (1 / max(cos_aoi, 1e-6) - 1), 0.0), 1.0)
            beam = dni * max(cos_aoi, 0.0) * iam
            total += p.area * (beam + dhi * (1 + up) / 2 + albedo * ghi * (1 - up) / 2)
        return min(max(self.efficiency[end] * total, 0.0), self.max_power)

    def to_dict(self) -> dict:
        d = asdict(self)
        d["max_power"] = None if not np.isfinite(self.max_power) else self.max_power
        return d

    @staticmethod
    def from_dict(d: dict) -> "SolarArray":
        d = dict(d)
        if d.get("max_power") is None:
            d["max_power"] = np.inf
        return SolarArray(**d)

