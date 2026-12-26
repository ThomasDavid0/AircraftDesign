"""A point-mass, time-stepped mission simulator.

The aircraft is a point with a position (x east, y north from home, m), a height
(m AMSL), a heading and a true airspeed, flown through a mission's legs
(waypoints.py) in a `MissionEnvironment` with a `PerformanceModel` and a
`Battery`. Each step:

- guidance gives a course over the ground: along the line between waypoints
  (with a cross-track correction), or around a loiter circle (with a radial
  correction); the heading is the course plus the crab angle the wind needs.
  The turn rate is limited by the bank limit, and the bank is the coordinated
  bank for the turn rate;
- commanded airspeeds are equivalent airspeeds, as ArduPilot's are (its
  airspeed sensor reads EAS): the true airspeed flown is the command times
  sqrt(rho0 / rho), and times `airspeed_scale` for a sensor that reads low
  (true / logged, as flightlog.airspeed_calibration estimates it);
- loiter radii are scaled by EAS2TAS^2 (rho0 / rho), as ArduPlane's L1
  controller does with NAVL1_LIM_BANK 0, and turns count from reaching the
  circle;
- the height is held by a climb rate proportional to the height error within
  the climb and sink limits; a climb is cut back to what the propulsion can do
  (the model's propulsion_ok); the airspeed follows the commanded one at a
  limited acceleration;
- the model gives the battery power for the airspeed, density, load factor,
  climb rate and acceleration, the solar cells give their power for the bank,
  pitch (taken as the flight path angle) and heading against the sun, and the
  battery is stepped on the difference;
- the wind is added to the air velocity to move the aircraft.

It starts in the air at home, at the ground height and the first commanded
airspeed (no ground roll). Landing is a descent at `land_sink` circling the
landing point down to the ground height. An unlimited loiter ends when the
energy left, less the energy to fly home and land, reaches the reserve (or at
`max_time`).

The result (`SimResult`) is a DataFrame, and `state()` and `environment()` give
it as a flightdata `State` and `Environment`, so it compares directly with a
logged or SITL flight.
"""

from dataclasses import dataclass, field

import numpy as np
import pandas as pd
from loguru import logger

from acdesign.atmosphere import ISA_RHO0
from acdesign.performance.model import PerformanceModel

from .battery import Battery
from .environment import MissionEnvironment
from .waypoints import Goto, Land, Leg, Loiter, Pattern, SetSpeed, Takeoff

G = 9.80665


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


@dataclass
class SimSettings:
    """How the autopilot flies, as its parameters say (see from_params)."""

    dt: float = 1.0  # s
    airspeed: float = 15.0  # m/s EAS, AIRSPEED_CRUISE
    airspeed_scale: float = 1.0  # true / indicated, for a miscalibrated sensor
    max_bank: float = np.radians(45)  # ROLL_LIMIT_DEG
    climb_max: float = 5.0  # m/s, TECS_CLMB_MAX
    sink_min: float = 2.0  # m/s, TECS_SINK_MIN (descending at idle)
    sink_max: float = 5.0  # m/s, TECS_SINK_MAX
    height_gain: float = 0.2  # 1/s, climb rate per m of height error
    accel_max: float = 1.0  # m/s^2, airspeed change
    wp_radius: float = 30.0  # m, WP_RADIUS
    loiter_radius: float = 60.0  # m, WP_LOITER_RAD
    rtl_altitude: float = 100.0  # m above home, RTL_ALTITUDE
    land_sink: float = 1.5  # m/s
    scale_loiter_radius: bool = True  # ArduPlane with NAVL1_LIM_BANK 0: radius x EAS2TAS^2
    turn_gain: float = 0.6  # 1/s, turn rate per radian of course error
    max_time: float = 12 * 3600.0  # s

    @staticmethod
    def from_params(params: dict, **kwargs) -> "SimSettings":
        """From ArduPlane parameters (a log's PARM, or a parameter file)."""
        p = params
        names = dict(
            airspeed=("AIRSPEED_CRUISE", 1.0), max_bank=("ROLL_LIMIT_DEG", np.pi / 180),
            climb_max=("TECS_CLMB_MAX", 1.0), sink_min=("TECS_SINK_MIN", 1.0), sink_max=("TECS_SINK_MAX", 1.0),
            wp_radius=("WP_RADIUS", 1.0), loiter_radius=("WP_LOITER_RAD", 1.0), rtl_altitude=("RTL_ALTITUDE", 1.0),
        )  # fmt: skip
        out = {k: p[n] * f for k, (n, f) in names.items() if n in p and p[n] > 0}
        if "airspeed" not in out and p.get("TRIM_ARSPD_CM", 0) > 0:  # older firmware
            out["airspeed"] = p["TRIM_ARSPD_CM"] / 100
        if "max_bank" not in out and p.get("LIM_ROLL_CD", 0) > 0:
            out["max_bank"] = np.radians(p["LIM_ROLL_CD"] / 100)
        if p.get("NAVL1_LIM_BANK", 0) > 0:  # radius set by a bank limit instead: not simulated, kept as given
            out["scale_loiter_radius"] = False
        if "rtl_altitude" not in out and p.get("ALT_HOLD_RTL", 0) > 0:
            out["rtl_altitude"] = p["ALT_HOLD_RTL"] / 100
        return SimSettings(**(out | kwargs))


def _expand_patterns(legs: list, cruise: float) -> list:
    """Each Pattern as its airspeed command and circles, then the airspeed
    command from before it (a script's speed does not outlast it)."""
    out, current = [], cruise
    for leg in legs:
        if isinstance(leg, SetSpeed):
            current = leg.airspeed or cruise
        if isinstance(leg, Pattern):
            out += [*leg.as_legs(), SetSpeed(current, leg.item)]
        else:
            out.append(leg)
    return out


@dataclass
class _Air:
    """The aircraft's state between steps."""

    t: float
    x: float
    y: float
    h: float
    psi: float  # heading, radians clockwise from north
    V: float  # true airspeed
    soc: float
    roll: float = 0.0


@dataclass
class SimResult:
    data: pd.DataFrame
    env: MissionEnvironment
    model: PerformanceModel
    battery: Battery
    end: str
    reason: str  # why it stopped
    legs: list = field(default_factory=list)

    def state(self):
        """The trajectory as a flightdata State in the environment's origin frame."""
        import geometry as g
        from flightdata import State

        d = self.data
        att = self.env.origin.rotation * g.Euler(d.roll.to_numpy(), d.pitch.to_numpy(), d.yaw.to_numpy())
        pos = g.Point(d.x.to_numpy(), d.y.to_numpy(), (d.h - self.env.site.alt).to_numpy())
        vel = att.inverse().transform_point(g.Point(d.vx.to_numpy(), d.vy.to_numpy(), d.climb.to_numpy()))
        return State(g.Time.from_t(d.t.to_numpy()), pos, att, vel)

    def environment(self):
        """The environment along the trajectory as a flightdata Environment."""
        return self.env.environment(self.data.t.to_numpy(), self.data.h.to_numpy())

    @property
    def summary(self) -> dict:
        d = self.data
        last = d.iloc[-1]
        return dict(
            end=self.end,
            reason=self.reason,
            duration=float(last.t - d.t.iloc[0]),
            energy_load=float(last.energy_load),
            energy_solar=float(last.energy_solar),
            energy_battery=float(last.energy_battery),
            soc_end=float(last.soc),
            soc_min=float(d.soc.min()),
            reserve=self.battery.reserve,
            min_stall_margin=float(d.stall_margin.min()),
            climb_limited_s=float(d.climb_limited.sum() * (d.t.iloc[1] - d.t.iloc[0]) if len(d) > 1 else 0),
        )


class Simulator:
    def __init__(
        self,
        model: PerformanceModel,
        battery: Battery,
        env: MissionEnvironment,
        settings: SimSettings | None = None,
        mass: float | None = None,
        power_scale: float = 1.0,
    ):
        """power_scale multiplies the model's battery power (the load), e.g. by
        the measured over predicted power of the flight so far."""
        self.model, self.battery, self.env = model, battery, env
        self.s = SimSettings() if settings is None else settings
        self.mass = model.mass if mass is None else mass
        self.power_scale = power_scale

    # --- helpers ---

    def tas(self, eas: float, rho: float) -> float:
        """The true airspeed flown for a commanded (equivalent) airspeed."""
        return eas * self.s.airspeed_scale * np.sqrt(ISA_RHO0 / rho)

    def _course_for_heading(self, chi_d: float, V: float, we: float, wn: float) -> float:
        """The heading that makes good the course chi_d in the wind (crab)."""
        cross = -we * np.cos(chi_d) + wn * np.sin(chi_d)  # wind component to the left of the course
        return chi_d + np.arcsin(np.clip(cross / max(V, 1e-3), -1, 1))

    def level_power(self, V, h, t=0.0, end="likely") -> float:
        e = self.env.at(t, h)
        return float(self.model.operate(V, e["rho"], e["T"], self.mass, end=end)["power"]) * self.power_scale

    def return_energy(self, t: float, x: float, y: float, h: float, end="likely") -> float:
        """Battery energy (Wh) to fly home from (x, y, h) at time t at the cruise
        airspeed and that height, against the wind, then descend at land_sink.
        No solar power is counted. inf if the aircraft can't make
        headway."""
        dist = np.hypot(x, y)
        e = self.env.at(t, h)
        V = self.tas(self.s.airspeed, float(e["rho"]))
        if dist < 1:
            ground = V
        else:
            ux, uy = -x / dist, -y / dist  # towards home
            along = e["wind_e"] * ux + e["wind_n"] * uy
            cross = -e["wind_e"] * uy + e["wind_n"] * ux
            ground = np.sqrt(max(V**2 - cross**2, 0)) + along
        if ground <= 0.5:
            return np.inf
        cruise = self.level_power(V, h, t, end) * dist / ground / 3600
        descent_time = max(h - self.env.site.alt, 0.0) / self.s.land_sink
        sink = self.model.operate(V, e["rho"], e["T"], self.mass, climb=-self.s.land_sink, end=end)["power"]
        return float(cruise + float(sink) * self.power_scale * descent_time / 3600)

    # --- guidance ---

    def _guide(self, leg, a: _Air, prev_xy, we, wn, mem: dict):
        """(desired course, turn-rate feed-forward, desired height, done)."""
        s = self.s
        if isinstance(leg, Takeoff):
            return mem.setdefault("course", a.psi), 0.0, leg.alt, a.h >= leg.alt - 2.0
        if isinstance(leg, Goto):
            x0, y0 = prev_xy
            dx, dy = leg.x - x0, leg.y - y0
            L = np.hypot(dx, dy)
            if L < 1:
                return np.arctan2(leg.x - a.x, leg.y - a.y), 0.0, leg.alt, True
            ux, uy = dx / L, dy / L
            along = (a.x - x0) * ux + (a.y - y0) * uy
            xt = -(a.x - x0) * uy + (a.y - y0) * ux  # positive left of the line
            togo = np.hypot(leg.x - a.x, leg.y - a.y)
            chi_line = np.arctan2(ux, uy)
            L1 = max(3 * a.V, 40.0)
            chi = chi_line + np.arctan2(xt, L1)  # steer back to the line (right if left of it)
            done = togo < s.wp_radius or along >= L
            return chi, 0.0, leg.alt, done
        if isinstance(leg, Loiter):
            R = abs(leg.radius)
            if s.scale_loiter_radius and leg.scaled:  # ArduPlane's L1 controller scales it with altitude
                R *= ISA_RHO0 / float(self.env.at(a.t, a.h)["rho"])
            sgn = 1.0 if leg.radius >= 0 else -1.0  # positive: clockwise
            dx, dy = a.x - leg.x, a.y - leg.y
            r = np.hypot(dx, dy)
            beta = np.arctan2(dx, dy)  # bearing of the aircraft from the centre
            corr = np.arctan2(r - R, max(R / 2, 20.0))
            chi = beta + sgn * (np.pi / 2 + corr)
            ff = sgn * a.V / R if r < 1.5 * R else 0.0
            on = "angle" in mem or abs(r - R) < 0.25 * R  # turns count from reaching the circle
            if on:
                if "angle" not in mem:
                    mem["angle"], mem["last_beta"], mem["t0"] = 0.0, beta, a.t
                mem["angle"] += abs(wrap(beta - mem["last_beta"]))
                mem["last_beta"] = beta
            if leg.to_alt:
                done = on and abs(a.h - leg.alt) < 2.0
            elif leg.turns is not None:
                done = mem.get("angle", 0.0) >= 2 * np.pi * leg.turns
            elif leg.time is not None:
                done = on and a.t - mem["t0"] >= leg.time
            else:
                done = False  # unlimited: ended by the simulator
            return chi, ff, leg.alt, done
        if isinstance(leg, Land):
            ground = self.env.site.alt
            if not mem.get("over"):
                togo = np.hypot(leg.x - a.x, leg.y - a.y)
                mem["over"] = togo < s.loiter_radius * 1.25
                return np.arctan2(leg.x - a.x, leg.y - a.y), 0.0, a.h, False
            sub = Loiter(leg.x, leg.y, ground, s.loiter_radius)
            chi, ff, _, _ = self._guide(sub, a, prev_xy, we, wn, mem)
            return chi, ff, ground, a.h <= ground + 0.5
        raise TypeError(f"no guidance for {type(leg).__name__}")

    # --- the run ---

    def run(
        self, legs: list[Leg], end: str = "likely", soc0: float = 1.0, heading0: float = 0.0, start: dict | None = None,
        t0: float = 0.0,
    ) -> SimResult:
        """Fly the legs from the ground at home at t0 (s from the environment's
        start: the launch time), or from `start`: the state in
        the air, a dict with t (s from the environment's start), x, y, h, psi
        (heading, radians), V (true airspeed), soc, leg (the index of the leg
        being flown), prev_xy (where that leg's line starts) and optionally
        airspeed (the EAS command; otherwise the last SetSpeed before the leg, or
        the cruise airspeed). max_time counts from the start. Leg indices are
        of `legs` as given (Patterns not yet expanded)."""
        s, m, bat = self.s, self.model, self.battery
        legs_in, legs = legs, _expand_patterns(legs, s.airspeed)
        if start is None:
            rho0 = float(self.env.at(t0, self.env.site.alt)["rho"])
            a = _Air(float(t0), 0.0, 0.0, self.env.site.alt, heading0, self.tas(s.airspeed, rho0), soc0)
            V_cmd, prev_xy, i_leg = s.airspeed, (0.0, 0.0), 0
        else:
            a = _Air(float(start["t"]), float(start["x"]), float(start["y"]), float(start["h"]), float(start["psi"]),
                     float(start["V"]), float(start["soc"]))  # fmt: skip
            i_leg = len(_expand_patterns(legs_in[: int(start.get("leg", 0))], s.airspeed))  # index before expanding
            prev_xy = tuple(start.get("prev_xy", (a.x, a.y)))
            speeds = [leg.airspeed for leg in legs[:i_leg] if isinstance(leg, SetSpeed)]
            V_cmd = start.get("airspeed") or (speeds[-1] if speeds else None) or s.airspeed
        t_start = a.t
        rows = []
        reason = "mission complete"
        reserve_wh = bat.energy_between(0, bat.reserve)
        n_climb = 16
        mem: dict = {}
        landing = False
        e_load = e_solar = e_batt = 0.0
        while i_leg < len(legs):
            leg = legs[i_leg]
            if isinstance(leg, SetSpeed):
                V_cmd = leg.airspeed or s.airspeed
                i_leg += 1
                continue
            env = self.env.at(a.t, a.h)
            we, wn = float(env["wind_e"]), float(env["wind_n"])
            chi_d, ff, h_d, done = self._guide(leg, a, prev_xy, we, wn, mem)
            if isinstance(leg, Loiter) and leg.unlimited:
                left = bat.energy_between(0, a.soc) - reserve_wh
                if left <= self.return_energy(a.t, a.x, a.y, a.h, end):
                    done = True
                    logger.info(f"unlimited loiter ends at {a.t:.0f} s: the energy left only takes it home")
            if done:
                if isinstance(leg, Land):
                    break
                if hasattr(leg, "x"):
                    prev_xy = (leg.x, leg.y) if not isinstance(leg, Loiter) else (a.x, a.y)
                elif isinstance(leg, Takeoff):
                    prev_xy = (a.x, a.y)
                i_leg += 1
                mem = {}
                continue
            landing = isinstance(leg, Land) and mem.get("over", False)

            # lateral
            psi_d = self._course_for_heading(chi_d, a.V, we, wn)
            rate_max = G * np.tan(s.max_bank) / max(a.V, 1.0)
            rate = np.clip(ff + s.turn_gain * wrap(psi_d - a.psi), -rate_max, rate_max)
            roll = float(np.arctan(a.V * rate / G))

            # airspeed
            dV = np.clip(self.tas(V_cmd, float(env["rho"])) - a.V, -s.accel_max * s.dt, s.accel_max * s.dt)
            dVdt = dV / s.dt

            # vertical
            if landing:
                climb_cmd = -s.land_sink
            else:
                climb_cmd = float(np.clip(s.height_gain * (h_d - a.h), -s.sink_max, s.climb_max))
                if isinstance(leg, Takeoff):
                    climb_cmd = s.climb_max
            n = 1 / np.cos(roll)
            rho, T = float(env["rho"]), float(env["T"])
            op = m.operate(a.V, rho, T, self.mass, n, climb_cmd, dVdt, end)
            climb, limited = climb_cmd, False
            if climb_cmd > 0 and not bool(op["propulsion_ok"]):
                cands = np.linspace(-s.sink_min, climb_cmd, n_climb)
                ops = m.operate(a.V, rho, T, self.mass, n, cands, dVdt, end)
                ok = np.flatnonzero(ops["propulsion_ok"])
                k = ok[-1] if len(ok) else 0
                climb, limited = float(cands[k]), True
                op = {key: v[k] for key, v in ops.items()}
            power = float(op["power"]) * self.power_scale
            gamma = float(np.arcsin(np.clip(climb / a.V, -1, 1)))
            solar = float(m.solar_power(roll, gamma, a.psi, env, end, self.env.albedo)) if "dni" in env else 0.0
            step = bat.step(a.soc, power - solar, s.dt)

            vx = a.V * np.cos(gamma) * np.sin(a.psi) + we
            vy = a.V * np.cos(gamma) * np.cos(a.psi) + wn
            e_load += power * s.dt / 3600
            e_solar += solar * s.dt / 3600
            e_batt += float(step["energy"])
            rows.append(
                (a.t, a.x, a.y, a.h, a.V, roll, gamma, a.psi, climb, climb_cmd, limited, vx, vy, we, wn, rho, T,
                 power, solar, power - solar, float(step["soc"]), float(step["voltage"]), float(step["current"]),
                 float(step["spilled"]), bool(step["ok"]), e_load, e_solar, e_batt, float(op["cl"]),
                 float(op["stall_margin"]), bool(op["propulsion_ok"]), bool(op["gliding"]), i_leg, leg.item,
                 type(leg).__name__)
            )  # fmt: skip

            a.t += s.dt
            a.x += vx * s.dt
            a.y += vy * s.dt
            a.h = max(a.h + climb * s.dt, self.env.site.alt) if not isinstance(leg, Takeoff) else a.h + climb * s.dt
            a.psi = float(np.mod(a.psi + rate * s.dt, 2 * np.pi))
            a.V += dV
            a.soc = float(step["soc"])
            a.roll = roll
            if a.soc <= 0:
                reason = "battery empty"
                break
            if a.t - t_start >= s.max_time:
                reason = "max_time reached"
                break
        cols = ["t", "x", "y", "h", "airspeed", "roll", "pitch", "yaw", "climb", "climb_cmd", "climb_limited", "vx",
                "vy", "wind_e", "wind_n", "rho", "T", "power_load", "power_solar", "power_battery", "soc", "voltage",
                "current", "solar_spilled", "battery_ok", "energy_load", "energy_solar", "energy_battery", "cl",
                "stall_margin", "propulsion_ok", "gliding", "leg", "item", "leg_kind"]  # fmt: skip
        data = pd.DataFrame(rows, columns=cols)
        data["ground_speed"] = np.hypot(data.vx, data.vy)
        data["height"] = data.h - self.env.site.alt
        if self.env.sun is not None and a.t > self.env.sun.t[-1] + s.dt:
            logger.warning(f"the mission runs to {a.t:.0f} s but the sun is tabulated to {self.env.sun.t[-1]:.0f} s: it is "
                           "held there (give the MissionEnvironment a longer duration)")  # fmt: skip
        return SimResult(data, self.env, m, bat, end, reason, legs)
