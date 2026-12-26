"""A made-up test flight of an aircraft whose true model is known."""

import numpy as np
import pandas as pd

from acdesign.atmosphere import ISA_RHO0, Atmosphere
from acdesign.flightlog import LogSetup
from acdesign.mission.environment import MissionEnvironment, Site
from acdesign.performance.model import ENDS, MomentumPropulsion, PerformanceModel, QuadraticPolar

UTC = pd.Timestamp("2027-01-05 11:30", tz="UTC")
SITE = Site(52.0, -1.0, 100.0, "UTC", "field")


def truth(predicted: PerformanceModel, cd0=0.024, k=0.035, efficiency=0.5, idle=25.0, off=12.0) -> PerformanceModel:
    return PerformanceModel(
        "truth", predicted.mass, predicted.S, predicted.chord, predicted.cl_max,
        {e: QuadraticPolar(cd0, k) for e in ENDS},
        {e: MomentumPropulsion(1, 0.47, efficiency, idle, off) for e in ENDS},
        solar=predicted.solar,
    )  # fmt: skip


def flight(true: PerformanceModel, speeds=(10.5, 12, 13.5, 15, 16.5), scale=1.05, wind=(3.0, -2.0), noise=1.0, seed=0,
           glides=True, max_throttle=100.0):  # fmt: skip
    """make_state(LogSetup): legs in opposite directions at each true airspeed,
    a climb back and, with glides, a glide on each. The logged airspeed reads
    1 / scale of the true one."""
    rng = np.random.default_rng(seed)
    dt, rows, alt, t = 0.1, [], 250.0, 0.0
    rows += [dict(t=i * dt, V=0.0, climb=0.0, yaw=0.0, throttle=0.0, alt=100.0) for i in range(200)]
    t = 20.0
    for V in np.repeat(speeds, 2):
        for i, yaw in enumerate((0.3, 0.3 + np.pi / 2, 0.3 + np.pi, 0.3 + 3 * np.pi / 2)):
            glide = glides and i % 2 == 0
            sink = float(true.sink_rate(V, Atmosphere.alt(alt).rho))
            climb = -sink if glide else (0.0 if i == 1 or not glides else 2 * sink)
            for _ in range(300):
                rows.append(dict(t=t, V=V, climb=climb, yaw=yaw, throttle=0.0 if glide else 50.0, alt=alt))
                alt += climb * dt
                t += dt
    d = pd.DataFrame(rows)
    d.loc[len(d) - 1, "throttle"] = max_throttle
    n = len(d)
    ground = (d.V == 0).to_numpy()
    rho = np.array([Atmosphere.alt(h).rho for h in np.round(d.alt, 0)])
    op = true.operate(np.where(ground, 12.0, d.V), rho, climb=d.climb.to_numpy())
    load = np.where(ground, 12.0, np.where(d.throttle > 0, op["power"], true.propulsion["likely"].off_power))
    load = np.maximum(load + noise * rng.normal(0, 3, n), 0.0)
    env = MissionEnvironment(SITE, UTC, float(d.t.iloc[-1]) + 60)
    solar = true.solar_power(np.zeros(n), np.zeros(n), d.yaw.to_numpy(), env.at(d.t.to_numpy(), d.alt.to_numpy()))
    volts = 30.0
    for _ in range(20):  # V = 30 - 0.04 I at I = load / V
        volts = 30.0 - 0.04 * load / volts
    vh = np.sqrt(np.clip(d.V**2 - d.climb**2, 0, None))
    logged = d.V / scale + noise * rng.normal(0, 0.05, n)

    def make_state(setup: LogSetup) -> pd.DataFrame:
        tas = logged * setup.airspeed_scale
        return pd.DataFrame(dict(
            t=d.t, tas=tas, eas=tas * np.sqrt(rho / ISA_RHO0), rho=rho, mu=1.8e-5, temperature=280.0,
            alt=d.alt + noise * rng.normal(0, 0.05, n), roll=0.01, pitch=0.0, yaw=d.yaw,
            vn=vh * np.cos(d.yaw) + wind[0], ve=vh * np.sin(d.yaw) + wind[1], vz=d.climb, wind_n=wind[0], wind_e=wind[1],
            throttle=d.throttle, power_prop=load, power_solar=solar, voltage=volts, current=load / volts,
            energy_used=np.cumsum(load) * dt / 3600, lat=52.0, lon=-1.0, airspeed_scale=setup.airspeed_scale,
        ))  # fmt: skip

    return make_state
