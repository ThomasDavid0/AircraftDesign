"""Replay MACE0's flights through its performance models: predicted against
measured battery energy.

Each log in MACE0_LOGS (work data, not in the repository) is read with its
airspeed scale applied (mace0_model.log_windows does the same), and the
predicted and hybrid models (mace0_model.py; the hybrid is the MACE0 model
carried into phase 2) are run along the airborne part of the flight
(acdesign.mission.replay). The sun is clear sky at the log's place and GPS time.

Then the mission of RESIM_LOG (flown in AUTO) is flown again by the simulator with
the hybrid model, its parameters, its EKF wind and the sun at its time, and
compared with the log item by item. Its first item (where the simulation starts
from the ground and the log from a hand launch) and its last (after which the
aircraft loiters, which is not simulated) are left out of the totals.

Printed only: nothing derived from the logs is written into the repository.

    python examples/solar_plane/mace0/mace0_replay.py
"""

from pathlib import Path

import numpy as np
import pandas as pd
from mace0_model import CHECK_LOGS, FIT_LOGS, LOGS, OUT, SETUP, SOLAR, predicted_model

import acdesign.environment  # noqa: F401  (loads .env, for MACE0_LOGS)
from acdesign.flightlog import FlightLog, LogSetup, airspeed_calibration, flight_state
from acdesign.mission.battery import Battery, fit_resistance
from acdesign.mission.environment import MissionEnvironment
from acdesign.mission.replay import airborne, compare_by_item, log_utc, replay, replay_environment, replay_summary
from acdesign.mission.simulator import SimSettings, Simulator
from acdesign.mission.waypoints import mission_from_log
from acdesign.performance.model import PerformanceModel

HERE = Path(__file__).parent
RESIM_LOG = "mace_02_thrust.bin"
# Two 4S packs in parallel; their capacity is not known (BATT_CAPACITY 3300 mAh
# is less than kenya_1 drew from each), so 2 x 5 Ah is assumed. It only sets
# the state of charge: the comparison is of energy.
CELLS, CAPACITY = 4, 10.0


def models() -> list[PerformanceModel]:
    out = [predicted_model()]
    hybrid = OUT / "mace0_hybrid.json"
    if hybrid.exists():
        m = PerformanceModel.load(hybrid)
        m.solar = m.solar or SOLAR
        out.append(m)
    else:
        print(f"{hybrid} not found: run mace0_model.py first for the hybrid model")
    return out


def state_of(name: str) -> tuple[pd.DataFrame, FlightLog]:
    log = FlightLog.read(LOGS / name)
    state = flight_state(log, SETUP)
    straight = ((state.tas > 8) & (state.roll.abs() < np.radians(20))).to_numpy()
    cal = airspeed_calibration(state, straight, log=name)
    return flight_state(log, LogSetup(SETUP.propulsion_batteries, SETUP.solar_batteries, cal.scale)), log


def main():
    pd.set_option("display.width", 250)
    if not all((LOGS / n).exists() for n in FIT_LOGS + CHECK_LOGS):
        print(f"MACE0 logs not found in {LOGS}; set MACE0_LOGS")
        return
    ms = models()
    rows = []
    for name in FIT_LOGS + CHECK_LOGS:
        state, log = state_of(name)
        utc0 = log_utc(log)
        env = replay_environment(state, utc0)
        for m in ms:
            rep = replay(m, state, env)
            s = replay_summary(rep)
            # the battery monitors' own energy count over the same span, as a check on the integration
            span = state[(state.t >= rep.t.iloc[0]) & (state.t <= rep.t.iloc[-1])].energy_used
            rows.append(dict(log=name, model=m.name, utc=f"{(utc0 + pd.to_timedelta(rep.t.iloc[0], 's')):%Y-%m-%d %H:%M}",
                             lat=round(env.site.lat, 1), bat_enrgtot=span.iloc[-1] - span.iloc[0], **s))  # fmt: skip
    df = pd.DataFrame(rows)
    df["battery_error"] = df.battery_measured - df.battery_likely  # Wh; a ratio means nothing near zero
    cols = ["log", "model", "utc", "lat", "duration_min", "motor_off_min", "bat_enrgtot", "load_measured", "load_low",
            "load_likely", "load_high", "load_ratio", "solar_measured", "solar_likely", "solar_ratio",
            "battery_measured", "battery_likely", "battery_error"]  # fmt: skip
    print("Energy over the airborne part of each flight (Wh); ratio is measured / model likely")
    print(df[cols].round(2).to_string(index=False))
    for model, g in df.groupby("model", sort=False):
        tot = g[["load_measured", "load_low", "load_likely", "load_high", "solar_measured", "solar_likely"]].sum()
        print(f"\n{model}, all flights: load measured {tot.load_measured:.0f} Wh against {tot.load_low:.0f} / "
              f"{tot.load_likely:.0f} / {tot.load_high:.0f} (low / likely / high), measured / likely "
              f"{tot.load_measured / tot.load_likely:.2f}; solar {tot.solar_measured:.0f} against clear-sky "
              f"{tot.solar_likely:.0f} ({tot.solar_measured / tot.solar_likely:.2f})")  # fmt: skip
    resimulate(ms[-1])


def resimulate(model: PerformanceModel, name: str = RESIM_LOG):
    """Fly the log's mission again in the simulator and compare item by item."""
    state, log = state_of(name)
    fly = state[airborne(state)]
    auto = fly[fly["mode"] == 10]
    t_auto = float(auto.t.iloc[0])
    r = fit_resistance(fly)
    battery = Battery(CELLS, CAPACITY, r["resistance"], reserve=0.2)
    env0 = replay_environment(state, log_utc(log))
    env = MissionEnvironment(env0.site, log_utc(log) + pd.to_timedelta(t_auto, "s"), float(auto.t.iloc[-1] - t_auto) + 600,
                             wind=env0.wind)  # fmt: skip
    p = log.params
    # the autopilot flies its (equivalent) airspeed commands on a sensor that reads low by the log's scale
    settings = SimSettings.from_params(p, dt=0.5, airspeed_scale=float(state.airspeed_scale.iloc[0]))
    legs = mission_from_log(log).legs(settings.loiter_radius, settings.rtl_altitude)
    sim = Simulator(model, battery, env, settings).run(legs, heading0=float(auto.yaw.iloc[0]))
    c = compare_by_item(sim.data, state)
    items = c[(c["item"] > c["item"].min()) & (c["item"] < c["item"].max())]
    tot = items[["log_duration", "sim_duration", "log_load", "sim_load", "log_solar", "sim_solar"]].sum()
    print(f"\n{name} flown again by the simulator ({model.name}; battery resistance {r['resistance']:.3f} ohm from "
          f"the log; wind {np.hypot(env.wind.east, env.wind.north).mean():.1f} m/s)")  # fmt: skip
    print(items.round(2).to_string(index=False))
    print(f"items {int(items['item'].min())}-{int(items['item'].max())}: time {tot.log_duration / 60:.1f} min logged, "
          f"{tot.sim_duration / 60:.1f} simulated; load {tot.log_load:.1f} Wh logged, {tot.sim_load:.1f} simulated "
          f"({tot.log_load / tot.sim_load:.2f}); solar {tot.log_solar:.1f} Wh logged, {tot.sim_solar:.1f} simulated")  # fmt: skip
    return items


if __name__ == "__main__":
    main()
