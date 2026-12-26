"""Checking the live tool on a replayed log: its predictions against what the
log then did.

`replay_check` steps a replay (sources.Replay, fed without waiting) through
the live path, and every `every` seconds of flight runs the monitor's update
and forward prediction, as the dashboard would. Each prediction's likely
battery energy over the next `horizons` (s) is compared with the energy the
log then drew from the battery (load less solar), so the model and the
simulator are checked together on the flight as it went (the simulator flies
the planned mission, the log what was flown: where they part, for a mode
change or a different path, so do the numbers).
"""

from __future__ import annotations

import numpy as np
import pandas as pd

from .monitor import Aircraft, LiveMonitor


def replay_check(source, aircraft: Aircraft, every: float = 60.0, horizons=(300.0, 600.0),
                 rate: float = 5.0, start: float = 60.0, **kwargs) -> tuple[pd.DataFrame, LiveMonitor]:  # fmt: skip
    """(one row per prediction from `start` s into the recording, the monitor
    at the end of the replay). kwargs go to LiveMonitor."""
    mon = LiveMonitor(source, aircraft, rate=rate, **kwargs)
    rows, preds = [], []
    t_next = None
    t0 = source.t0
    while not source.done:
        if t_next is None:
            source.feed_until(t0 + start)
            t_next = start
        else:
            source.feed_until(t0 + t_next)
        t_next += every
        lt = mon.update()
        est = lt.get("estimate")
        if est is None or not est["airborne"]:
            continue
        pred = mon.predict()
        if pred is None or len(pred.summary) == 0:
            continue
        s = pred.summary.set_index("end")
        res = lt.get("residual") or {}
        row = dict(t=est["t"], mode=est["mode"], item=est["mission_item"], soc=est["soc_count"],
                   energy_net=est["energy_net"], plan=pred.plan, seconds=pred.seconds, cloud=pred.cloud,
                   ratio_flight=res.get("flight", {}).get("ratio", np.nan), alarm=bool(lt.get("alarms")))  # fmt: skip
        for end in s.index:
            row[f"{end}_minutes_left"] = s.loc[end, "minutes_left"]
            row[f"{end}_to_landing_wh"] = s.loc[end, "energy_to_landing_wh"]
            row[f"{end}_minutes_to_landing"] = s.loc[end, "minutes_to_landing"]
        tr = pred.track_likely
        for h in horizons:
            row[f"pred_{h:.0f}s_wh"] = float(np.interp(h, tr.t, tr.energy_battery)) if tr.t.iloc[-1] >= h else np.nan
        rows.append(row)
        preds.append(pred)
    mon.update()
    out = pd.DataFrame(rows)
    if len(out) == 0:
        return out, mon
    # what the log then drew
    st = mon.latest["state"]
    dt = 1 / rate
    net = st.energy_used.to_numpy() - np.nancumsum(st.power_solar.to_numpy()) * dt / 3600
    for h in horizons:
        now = np.interp(out.t, st.t, net)
        later = np.interp(out.t + h, st.t, net, right=np.nan)
        out[f"actual_{h:.0f}s_wh"] = later - now
        out[f"ratio_{h:.0f}s"] = out[f"actual_{h:.0f}s_wh"] / out[f"pred_{h:.0f}s_wh"]
    return out, mon
