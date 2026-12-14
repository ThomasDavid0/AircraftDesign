"""The live tool's dashboard: a local Plotly Dash page.

It listens and advises: it reads MAVLink (or replays a log through the same
path), estimates the state, compares the measured power with the model and
predicts the rest of the mission, and never sends anything to the aircraft.
It runs on the field laptop with no internet (Dash serves its own scripts), on
Windows and Linux.

    acdesign-live --aircraft aircraft.json --listen udpin:0.0.0.0:14550
    acdesign-live --aircraft aircraft.json --replay flight.tlog --speed 10
    acdesign-live --aircraft aircraft.json --replay flight.bin --speed 20 --start 600

then open http://127.0.0.1:8050. The aircraft file is described in
`monitor.Aircraft.from_json` (the model, battery, battery monitors, airspeed
scale and the .waypoints file). Mission Planner's MAVLink mirror (Ctrl-F,
MAVLink, UDP client to this laptop's port 14550, Write unticked) or SITL's
UDP output feeds --listen.
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import numpy as np
import pandas as pd
from loguru import logger

from .monitor import Aircraft, LiveMonitor
from .sources import Replay, listen

# colours: the dataviz reference palette (series) and status
BLUE, ORANGE, AQUA, VIOLET = "#2a78d6", "#eb6834", "#1baf7a", "#6250d6"
INK, INK2, MUTED, GRID, SURFACE = "#0b0b0b", "#52514e", "#8a8984", "#e6e5e1", "#fcfcfb"
CRITICAL, WARNING, GOOD = "#d03b3b", "#c98500", "#008300"
END_COLOURS = {"low": AQUA, "likely": BLUE, "high": ORANGE, "measured": VIOLET}

CSS = f"""
body {{ margin: 0; background: {SURFACE}; color: {INK}; font-family: system-ui, -apple-system, Segoe UI, sans-serif; }}
.wrap {{ padding: 12px 16px; max-width: 1600px; margin: 0 auto; }}
.top {{ display: flex; flex-wrap: wrap; gap: 8px 24px; align-items: baseline; }}
.top h1 {{ font-size: 20px; margin: 0; }}
.muted {{ color: {INK2}; font-size: 13px; }}
.alarms {{ margin: 8px 0; }}
.alarm {{ background: #fbe9e9; border-left: 4px solid {CRITICAL}; padding: 6px 10px; margin: 4px 0; font-weight: 600; }}
.ok {{ background: #eaf5ea; border-left: 4px solid {GOOD}; padding: 6px 10px; margin: 4px 0; }}
.tiles {{ display: grid; grid-template-columns: repeat(auto-fill, minmax(150px, 1fr)); gap: 8px; margin: 8px 0; }}
.tile {{ background: white; border: 1px solid {GRID}; border-radius: 6px; padding: 8px 10px; }}
.tile .k {{ color: {INK2}; font-size: 12px; }}
.tile .v {{ font-size: 22px; font-weight: 600; font-variant-numeric: tabular-nums; }}
.tile .s {{ color: {INK2}; font-size: 12px; font-variant-numeric: tabular-nums; }}
.cards {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(320px, 1fr)); gap: 8px; }}
.card {{ background: white; border: 1px solid {GRID}; border-radius: 6px; padding: 8px 12px; }}
.card h2 {{ font-size: 14px; margin: 2px 0 6px; }}
.wide {{ grid-column: span 2; }}
@media (max-width: 760px) {{ .wide {{ grid-column: auto; }} .charts {{ grid-template-columns: 1fr; }} }}
table {{ border-collapse: collapse; width: 100%; font-size: 13px; font-variant-numeric: tabular-nums; }}
th, td {{ text-align: right; padding: 3px 6px; border-bottom: 1px solid {GRID}; }}
th:first-child, td:first-child {{ text-align: left; }}
.charts {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(480px, 1fr)); gap: 8px; margin-top: 8px; }}
.bad {{ color: {CRITICAL}; font-weight: 600; }}
"""


def _f(v, fmt="{:.1f}", none="-"):
    try:
        return none if v is None or not np.isfinite(v) else fmt.format(v)
    except TypeError:
        return none


def _layout_fig(fig, title, ytitle, xtitle="minutes"):
    fig.update_layout(
        title=dict(text=title, font=dict(size=14, color=INK)), margin=dict(l=50, r=10, t=36, b=36), height=300,
        paper_bgcolor="white", plot_bgcolor="white", font=dict(color=INK2, size=12), hovermode="x unified",
        legend=dict(orientation="h", y=-0.2, x=0), uirevision="keep",
    )  # fmt: skip
    fig.update_xaxes(title=xtitle, gridcolor=GRID, zeroline=False)
    fig.update_yaxes(title=ytitle, gridcolor=GRID, zeroline=False)
    return fig


def figures(lt: dict) -> dict:
    """The page's charts from the monitor's latest."""
    import plotly.graph_objects as go

    state, rep, pred = lt.get("state"), lt.get("replay"), lt.get("prediction")
    est, res = lt.get("estimate"), lt.get("residual") or {}
    out = {}
    t0 = float(state.t.iloc[0]) if state is not None else 0.0
    thin = lambda d, n=1500: d.iloc[:: max(len(d) // n, 1)]  # noqa: E731

    # map: x east, y north from home
    fig = go.Figure()
    mission = lt.get("mission")
    if mission is not None:
        from acdesign.mission.waypoints import Goto, Loiter

        legs = mission.legs()
        xs = [leg.x for leg in legs if isinstance(leg, Goto | Loiter)]
        ys = [leg.y for leg in legs if isinstance(leg, Goto | Loiter)]
        fig.add_trace(go.Scatter(x=xs, y=ys, mode="lines+markers", name="mission", line=dict(color=MUTED, width=1.5,
                                 dash="dot"), marker=dict(size=8, color=MUTED)))  # fmt: skip
    if state is not None and est is not None:
        from .predict import _local

        s = thin(state.dropna(subset=["lat"]))
        if len(s):
            x, y = _local(s, lt["home"])
            fig.add_trace(go.Scatter(x=x, y=y, mode="lines", name="flown", line=dict(color=BLUE, width=2)))
        fig.add_trace(go.Scatter(x=[est["x"]], y=[est["y"]], mode="markers", name="now",
                                 marker=dict(size=12, color=BLUE, line=dict(color="white", width=2))))  # fmt: skip
    if pred is not None and len(pred.track):
        fig.add_trace(go.Scatter(x=pred.track.x, y=pred.track.y, mode="lines", name="predicted (likely)",
                                 line=dict(color=ORANGE, width=2, dash="dash")))  # fmt: skip
    fig.add_trace(go.Scatter(x=[0], y=[0], mode="markers", name="home", marker=dict(size=10, symbol="square",
                                                                                     color=INK)))  # fmt: skip
    _layout_fig(fig, "Track (m from home)", "north (m)", "east (m)")
    fig.update_layout(hovermode="closest", height=420)
    fig.update_yaxes(scaleanchor="x", scaleratio=1)
    out["map"] = fig

    # power: measured load against the model's band
    fig = go.Figure()
    if rep is not None and len(rep):
        r = thin(rep)
        m = (r.t - t0) / 60
        fig.add_trace(go.Scatter(x=m, y=r.load_high, mode="lines", line=dict(width=0), showlegend=False,
                                 hoverinfo="skip"))  # fmt: skip
        fig.add_trace(go.Scatter(x=m, y=r.load_low, mode="lines", line=dict(width=0), fill="tonexty",
                                 fillcolor="rgba(235,104,52,0.18)", name="model low-high"))  # fmt: skip
        fig.add_trace(go.Scatter(x=m, y=r.load_likely, mode="lines", name="model likely",
                                 line=dict(color=ORANGE, width=2)))  # fmt: skip
        fig.add_trace(go.Scatter(x=m, y=r.power_prop.rolling(5, min_periods=1).mean(), mode="lines",
                                 name="measured load", line=dict(color=BLUE, width=2)))  # fmt: skip
        if r.power_solar.abs().max() > 0 or r.solar_likely.max() > 0:
            fig.add_trace(go.Scatter(x=m, y=r.power_solar, mode="lines", name="measured solar",
                                     line=dict(color=AQUA, width=2)))  # fmt: skip
            fig.add_trace(go.Scatter(x=m, y=r.solar_likely, mode="lines", name="solar model (clear sky)",
                                     line=dict(color=AQUA, width=2, dash="dot")))  # fmt: skip
    out["power"] = _layout_fig(fig, "Battery power (W)", "W")

    # residual: the rolling measured / model ratio against the band
    fig = go.Figure()
    ser = res.get("series")
    if ser is not None and len(ser):
        s = thin(ser.dropna(subset=["ratio"]))
        m = (s.t - t0) / 60
        fig.add_trace(go.Scatter(x=m, y=s.high, mode="lines", line=dict(width=0), showlegend=False, hoverinfo="skip"))
        fig.add_trace(go.Scatter(x=m, y=s.low, mode="lines", line=dict(width=0), fill="tonexty",
                                 fillcolor="rgba(235,104,52,0.18)", name="model band"))  # fmt: skip
        fig.add_trace(go.Scatter(x=m, y=s.ratio, mode="lines", name="measured / model (5 min)",
                                 line=dict(color=BLUE, width=2)))  # fmt: skip
        if s.solar_ratio.notna().any():
            fig.add_trace(go.Scatter(x=m, y=s.solar_ratio, mode="lines", name="solar measured / clear sky",
                                     line=dict(color=AQUA, width=2)))  # fmt: skip
        fig.add_hline(y=1.0, line=dict(color=MUTED, width=1))
    out["residual"] = _layout_fig(fig, "Model against measurement", "ratio")

    # height, flown and predicted
    fig = go.Figure()
    if state is not None and est is not None:
        s = thin(state)
        home_alt = float(lt["home"].alt[0])
        fig.add_trace(go.Scatter(x=(s.t - t0) / 60, y=s.alt - home_alt, mode="lines", name="flown",
                                 line=dict(color=BLUE, width=2)))  # fmt: skip
        if pred is not None and len(pred.track):
            tn = (est["t"] - t0) / 60
            fig.add_trace(go.Scatter(x=tn + pred.track.t / 60, y=pred.track.h - home_alt, mode="lines",
                                     name="predicted (likely)", line=dict(color=ORANGE, width=2, dash="dash")))  # fmt: skip
    out["height"] = _layout_fig(fig, "Height above home (m)", "m")

    # state of charge, flown and predicted
    fig = go.Figure()
    if state is not None and est is not None and lt.get("soc_series") is not None:
        ss = thin(lt["soc_series"])
        fig.add_trace(go.Scatter(x=(ss.t - t0) / 60, y=100 * ss.soc, mode="lines", name="counted",
                                 line=dict(color=BLUE, width=2)))  # fmt: skip
        if pred is not None and len(pred.track):
            tn = (est["t"] - t0) / 60
            fig.add_trace(go.Scatter(x=tn + pred.track.t / 60, y=100 * pred.track.soc, mode="lines",
                                     name="predicted (likely)", line=dict(color=ORANGE, width=2, dash="dash")))  # fmt: skip
        fig.add_hline(y=100 * lt["reserve"], line=dict(color=CRITICAL, width=1, dash="dot"),
                      annotation_text="reserve", annotation_font_color=INK2)  # fmt: skip
    out["soc"] = _layout_fig(fig, "Battery state of charge (%)", "%")
    return out


def make_app(monitor: LiveMonitor, refresh: float = 2.0):
    from dash import Dash, Input, Output, dcc, html

    app = Dash(__name__, title="acdesign live", update_title=None, serve_locally=True)
    app.index_string = app.index_string.replace("</head>", f"<style>{CSS}</style></head>")
    src = monitor.source
    app.layout = html.Div(className="wrap", children=[
        html.Div(className="top", children=[
            html.H1("acdesign live"),
            html.Span(f"{getattr(src, 'name', '')} · read only: listens, never sends", className="muted"),
            html.Span(id="link", className="muted"),
        ]),
        html.Div(id="alarms", className="alarms"),
        html.Div(id="tiles", className="tiles"),
        html.Div(className="cards", children=[
            html.Div(className="card wide", children=[html.H2("Forward prediction"), html.Div(id="plan", className="muted"),
                                                  html.Div(id="prediction")]),
            html.Div(className="card", children=[html.H2("Best airspeed in this wind (likely)"), html.Div(id="best")]),
            html.Div(className="card", children=[html.H2("Model against measurement"), html.Div(id="model")]),
            html.Div(className="card", children=[html.H2("Airspeed calibration"), html.Div(id="calibration")]),
        ]),
        html.Div(className="charts", children=[dcc.Graph(id=k, config=dict(displaylogo=False))
                                               for k in ("map", "power", "residual", "height", "soc")]),
        dcc.Interval(id="tick", interval=int(refresh * 1000)),
    ])  # fmt: skip

    def tile(k, v, s=""):
        return html.Div(className="tile", children=[html.Div(k, className="k"), html.Div(v, className="v"),
                                                    html.Div(s, className="s")])  # fmt: skip

    def table(df: pd.DataFrame, cols: dict[str, tuple[str, str]], bad=None):
        head = html.Tr([html.Th(label) for label, _ in cols.values()])
        rows = []
        for _, r in df.iterrows():
            cells = []
            for c, (_, fmt) in cols.items():
                v = r[c]
                txt = fmt.format(v) if isinstance(v, int | float | np.floating) and np.isfinite(v) else (
                    "never" if isinstance(v, float) and np.isinf(v) else str(v))  # fmt: skip
                cells.append(html.Td(txt, className="bad" if bad and bad(c, r) else None))
            rows.append(html.Tr(cells))
        return html.Table([html.Thead(head), html.Tbody(rows)])

    outputs = [Output(k, "children") for k in ("link", "alarms", "tiles", "plan", "prediction", "best", "model",
                                               "calibration")] + [Output(k, "figure") for k in
                                                                  ("map", "power", "residual", "height", "soc")]  # fmt: skip

    @app.callback(*outputs, Input("tick", "n_intervals"))
    def refresh_page(_):
        lt = monitor.latest
        est, pred, cal, res = lt.get("estimate"), lt.get("prediction"), lt.get("calibration"), lt.get("residual")
        age = getattr(src, "last_message_age", None)
        link = f"last message {_f(age, '{:.1f}')} s ago" if age is not None else ""
        if isinstance(src, Replay):
            link = f"replay at {src.speed or 'max'}x: {src.clock / 60:.1f} of {src.duration / 60:.1f} min"
            link += " (finished)" if src.done else ""
        if est is not None:
            link += f" · t {est['t']:.0f} s"
        if pred is not None:
            link += f" · prediction {pred.seconds:.2f} s, {est['t'] - pred.t:.0f} s old" if est else ""
        alarms = [html.Div(a, className="alarm") for a in lt.get("alarms", [])]
        alarms += [html.Div(f"error: {e}", className="alarm") for e in lt.get("errors", [])[-2:]]
        if not alarms:
            alarms = [html.Div(lt.get("status", ""), className="ok")]
        if est is None:
            import plotly.graph_objects as go

            return [link, alarms] + [html.Div()] * 6 + [_layout_fig(go.Figure(), "", "") for _ in range(5)]
        tiles = [
            tile("Height", f"{est['height']:.0f} m", f"{est['alt']:.0f} m AMSL"),
            tile("Airspeed", f"{est['eas']:.1f} m/s", f"EAS · {est['tas']:.1f} true"),
            tile("Ground speed", f"{est['ground_speed']:.1f} m/s", f"climb {est['climb']:+.1f} m/s"),
            tile("Wind", f"{est['wind_speed']:.1f} m/s", f"from {est['wind_from']:.0f}°"),
            tile("Load", f"{est['power_load']:.0f} W", f"{est['voltage']:.2f} V · {est['current']:.1f} A"),
            tile("Solar", f"{est['power_solar']:.0f} W", f"{est['energy_solar']:.1f} Wh in"),
            tile("Battery used", f"{est['energy_net']:.1f} Wh", f"load {est['energy_load']:.1f} Wh"),
            tile("State of charge", f"{100 * est['soc_count']:.0f} %",
                 f"counted · {100 * est['soc_voltage']:.0f} % from voltage"),
            tile("Mode", est["mode"], f"item {est['mission_item']}"),
            tile("From home", f"{est['distance'] / 1000:.2f} km", "flying" if est["airborne"] else "on the ground"),
        ]  # fmt: skip
        plan, prediction, best = "waiting for the first prediction", html.Div(), html.Div()
        if pred is not None and len(pred.summary):
            plan = pred.plan
            sm = pred.summary.copy()
            ends = sorted(set(sm.reason) - {"mission complete"})
            if ends:
                plan += f" · stops early: {', '.join(ends)}"
            if pred.forecast:
                plan += f" · sun now at {pred.cloud:.0%} of clear sky, then as forecast · {pred.forecast}"
            elif pred.cloud != 1.0:
                plan += f" · sun at {pred.cloud:.0%} of clear sky (as measured)"
            sm["soc_end"] = 100 * sm.soc_end
            nxt = []
            for end in sm.end:
                lg = pred.legs[pred.legs.end == end] if len(pred.legs) else pred.legs
                nxt.append("ok" if len(lg) and lg.ok.all() else "; ".join(p for p in lg.problems if p) or "-")
            sm["next"] = nxt
            prediction = table(sm, {"end": ("end", "{}"), "soc_end": ("SoC at end %", "{:.0f}"),
                                    "margin_wh": ("over reserve Wh", "{:.1f}"),
                                    "minutes_to_landing": ("to landing min", "{:.1f}"),
                                    "pnr_minutes": ("no return in min", "{:.1f}"), "next": ("next legs", "{}")},
                               bad=lambda c, r: (c == "margin_wh" and r.margin_wh < 0) or (
                                   c == "pnr_minutes" and r.pnr_minutes < 5) or (c == "next" and r.next != "ok"))  # fmt: skip
            b = pred.best
            rows = [("endurance (least power)", "endurance"), ("this leg (least energy / km)", "leg"),
                    ("towards home", "home")]  # fmt: skip
            best = html.Table([html.Thead(html.Tr([html.Th(""), html.Th("EAS m/s"), html.Th("true m/s"),
                                                   html.Th("ground m/s")]))] + [html.Tbody([
                html.Tr([html.Td(label), html.Td(_f(b.get(f"{k}_eas"))), html.Td(_f(b.get(f"{k}_tas"))),
                         html.Td(_f(b.get(f"{k}_ground")))]) for label, k in rows if f"{k}_eas" in b])] + [
                html.Div(f"stall {b.get('stall_eas', np.nan):.1f} m/s EAS"
                         + ("" if b.get("polar_range", True) else "; outside the polar's range"), className="muted")])  # fmt: skip
        model = html.Div(res.get("status", "") if res else "")
        if res and res.get("ready"):
            rows = [(lbl, res[k]) for lbl, k in (("last minute", "last_60s"), ("last 5 minutes", "last_300s"),
                                                  ("whole flight", "flight"))]  # fmt: skip
            model = html.Div([
                html.Table([html.Thead(html.Tr([html.Th(""), html.Th("measured / likely"), html.Th("band"),
                                                html.Th("solar / clear sky")]))] + [html.Tbody([
                    html.Tr([html.Td(lbl), html.Td(_f(r["ratio"], "{:.2f}")),
                             html.Td(f"{r['low']:.2f}-{r['high']:.2f}"), html.Td(_f(r["solar_ratio"], "{:.2f}"))])
                    for lbl, r in rows])]),
                html.Div(res["status"], className="bad" if res.get("alarm") else "muted"),
            ])  # fmt: skip
        calib = html.Div()
        if cal:
            calib = html.Div([
                html.Div(f"scale {_f(cal.get('scale'), '{:.3f}')} (true / logged) · rms {_f(cal.get('rms'), '{:.2f}')} m/s"
                         f" · in use {_f(cal.get('applied'), '{:.3f}')}" if cal.get("ready") else cal.get("status", "")),
                *[html.Div(n, className="muted") for n in cal.get("notes", [])],
                *[html.Div(w, className="bad") for w in cal.get("warnings", [])],
            ])  # fmt: skip
        f = figures(lt)
        return [link, alarms, tiles, plan, prediction, best, model, calib] + [f[k] for k in
                                                                             ("map", "power", "residual", "height", "soc")]  # fmt: skip

    return app


def build_source(args):
    if args.listen:
        return listen(args.listen, tlog=args.record)
    path = Path(args.replay)
    if path.suffix.lower() == ".tlog":
        return Replay.from_tlog(path, speed=args.speed, udp_out=args.udp_out, start=args.start).start()
    return Replay.from_bin(path, speed=args.speed, udp_out=args.udp_out, start=args.start).start()


def main(argv=None):
    ap = argparse.ArgumentParser(description="acdesign live: telemetry, model and forward prediction (read only)")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--listen", metavar="DEVICE", help="pymavlink connection, e.g. udpin:0.0.0.0:14550")
    src.add_argument("--replay", metavar="FILE", help="a .tlog or .bin to replay through the live path")
    ap.add_argument("--aircraft", required=True, type=Path, help="aircraft file (see monitor.Aircraft.from_json)")
    ap.add_argument("--waypoints", type=Path, help="mission file (overrides the aircraft file's)")
    ap.add_argument("--speed", type=float, default=10.0, help="replay speed, times real time")
    ap.add_argument("--start", type=float, default=0.0, help="replay from this many seconds in")
    ap.add_argument("--udp-out", help="replay: also send the messages to host:port")
    ap.add_argument("--record", type=Path, help="listen: also record what arrives as a .tlog")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8050)
    ap.add_argument("--predict-every", type=float, default=5.0, help="seconds between forward predictions")
    ap.add_argument("--forecast", help="a cached forecast file (mission.forecast), or 'auto' to fetch one for the "
                    "home site and the flight's time (or use the newest cached one offline)")  # fmt: skip
    ap.add_argument("--forecast-folder", type=Path, help="where forecasts are cached (default ACDESIGN_CACHE/forecasts)")
    ap.add_argument("--no-dash", action="store_true", help="print a summary every 10 s instead of serving the page")
    a = ap.parse_args(argv)

    ac = Aircraft.from_json(a.aircraft)
    if a.waypoints:
        from acdesign.mission.waypoints import read_waypoints

        ac.mission = read_waypoints(a.waypoints)
    source = build_source(a)
    mon = LiveMonitor(source, ac, predict_every=a.predict_every, forecast=a.forecast,
                      forecast_folder=a.forecast_folder).start()  # fmt: skip
    try:
        if a.no_dash:
            while True:
                time.sleep(10)
                print(text_summary(mon.latest))
                if getattr(source, "done", False):
                    time.sleep(a.predict_every + 2)
                    print(text_summary(mon.latest))
                    break
        else:
            logger.info(f"dashboard at http://{a.host}:{a.port}")
            make_app(mon).run(host=a.host, port=a.port, debug=False)
    except KeyboardInterrupt:
        pass
    finally:
        mon.stop()


def text_summary(lt: dict) -> str:
    est, pred, res = lt.get("estimate"), lt.get("prediction"), lt.get("residual") or {}
    if est is None:
        return lt.get("status", "")
    out = [f"t {est['t']:.0f} s {est['mode']} item {est['mission_item']}: {est['height']:.0f} m, EAS {est['eas']:.1f}, "
           f"wind {est['wind_speed']:.1f} from {est['wind_from']:.0f}, load {est['power_load']:.0f} W, "
           f"used {est['energy_net']:.1f} Wh, SoC {100 * est['soc_count']:.0f} %"]  # fmt: skip
    if res.get("ready"):
        out.append(f"  measured / model: 5 min {res['last_300s']['ratio']:.2f}, flight {res['flight']['ratio']:.2f} "
                   f"({res['status']})")  # fmt: skip
    if pred is not None and len(pred.summary):
        for r in pred.summary.itertuples():
            out.append(f"  {r.end:8s} SoC at end {100 * r.soc_end:.0f} % ({r.margin_wh:+.1f} Wh over reserve), "
                       f"{r.minutes_left:.1f} min left, no return "
                       + ("before the end" if np.isinf(r.pnr_minutes) else f"in {r.pnr_minutes:.1f} min") + f" ({r.reason})")  # fmt: skip
    for a in lt.get("alarms", []):
        out.append(f"  ALARM {a}")
    return "\n".join(out)


if __name__ == "__main__":
    main()
