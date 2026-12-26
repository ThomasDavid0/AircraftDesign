"""The live tool's forward prediction on MACE0's Kenya flight, with and without
a forecast.

kenya_1 (the check log, in MACE0_LOGS: work data, not in the repository) is
replayed through the live path (its .bin turned into telemetry) with the hybrid
model, and every `--every` seconds the forward prediction's likely battery
energy over the next 5 and 10 minutes is compared with what the log then drew
(acdesign.live.check.replay_check). It is run:

- "measured": as in phase 3, ArduPilot's wind and the last five minutes'
  measured over clear-sky solar power, both held for the whole prediction;
- "forecast": the forecast for the flight's place and time (Open-Meteo's
  historical forecast archive, cached) ahead, with ArduPilot's wind and the
  measured solar fraction now, fading over cloud_tau (30 min);
- "forecast, cloud_tau 0": the forecast's cloud alone;
- "forecast, cloud_tau inf": the measured solar fraction now kept, shaped by
  the forecast's cloud against time.

Printed only: nothing derived from the logs is written into the repository.

    python examples/solar_plane/mace0/mace0_live_check.py [--every 120]
"""

import argparse

import numpy as np
import pandas as pd
from mace0_model import LOGS, OUT, SETUP, SOLAR
from mace0_replay import CAPACITY, CELLS, state_of

import acdesign.environment  # noqa: F401  (loads .env, for MACE0_LOGS)
from acdesign.flightlog import LogSetup
from acdesign.live.check import replay_check
from acdesign.live.monitor import Aircraft
from acdesign.live.sources import Replay
from acdesign.mission.battery import Battery, fit_resistance
from acdesign.mission.replay import airborne
from acdesign.performance.model import PerformanceModel

NAME = "kenya_1.BIN"
RUNS = {
    "measured": dict(),
    "forecast": dict(forecast="auto"),
    "forecast, cloud_tau 0": dict(forecast="auto", cloud_tau=0.0),
    "forecast, cloud_tau inf": dict(forecast="auto", cloud_tau=np.inf),
}


def aircraft() -> Aircraft:
    model = PerformanceModel.load(OUT / "mace0_hybrid.json")
    model.solar = model.solar or SOLAR
    state, _ = state_of(NAME)
    r = fit_resistance(state[airborne(state)])
    scale = float(state.airspeed_scale.iloc[0])
    setup = LogSetup(SETUP.propulsion_batteries, SETUP.solar_batteries, scale)
    return Aircraft(model, Battery(CELLS, CAPACITY, r["resistance"], reserve=0.2), setup)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--every", type=float, default=120.0)
    ap.add_argument("--runs", nargs="*", default=list(RUNS))
    args = ap.parse_args()
    pd.set_option("display.width", 250)
    if not (LOGS / NAME).exists() or not (OUT / "mace0_hybrid.json").exists():
        print(f"needs {LOGS / NAME} and {OUT / 'mace0_hybrid.json'} (mace0_model.py)")
        return
    ac = aircraft()
    out = {}
    for label in args.runs:
        src = Replay.from_bin(LOGS / NAME, speed=None)
        df, mon = replay_check(src, ac, every=args.every, **RUNS[label])
        out[label] = df
        if label != "measured" and mon.fc is not None:
            print(f"{label}: {mon.fc['describe']}")
    cols = ["t", "mode", "item", "cloud", "pred_300s_wh", "actual_300s_wh", "pred_600s_wh", "actual_600s_wh"]
    for label, df in out.items():
        print(f"\n{label}")
        print(df[cols].round(2).to_string(index=False))
    rows = []
    for label, df in out.items():
        r = dict(run=label, n=len(df))
        for h in (300, 600):
            err = (df[f"actual_{h}s_wh"] - df[f"pred_{h}s_wh"]).dropna()
            r[f"bias_{h}s_wh"] = err.mean()
            r[f"rms_{h}s_wh"] = np.sqrt((err**2).mean())
            r[f"max_abs_{h}s_wh"] = err.abs().max()
        loiter = df[df["mode"] == "AUTO"]
        err = (loiter["actual_600s_wh"] - loiter["pred_600s_wh"]).dropna()
        r["auto_rms_600s_wh"] = np.sqrt((err**2).mean())
        rows.append(r)
    print("\nactual less predicted battery energy (Wh) over the next 5 and 10 minutes")
    print(pd.DataFrame(rows).round(2).to_string(index=False))


if __name__ == "__main__":
    main()
