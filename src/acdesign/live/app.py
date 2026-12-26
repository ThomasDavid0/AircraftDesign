"""The live tool's dashboard: one local Plotly Dash page that fits a screen.

It listens and advises: it reads MAVLink (or replays a log through the same
path), compares the aircraft with its model and predicts the rest of the
mission, and never sends anything to the aircraft. The ground station (Mission
Planner) shows the state; this page shows only what it does not:

- drag and propulsion against the model in 10 s bins against time (bins.py):
  a sudden change says something on the aircraft has changed;
- the best airspeed to the next waypoint in the current wind (least energy
  per kilometre over the ground), or the endurance speed on a loiter;
- the battery (state of charge, with the charge drawn) and the height against
  time, flown and predicted to the end of the mission, with the waypoints.

It runs on the field laptop with no internet (Dash serves its own scripts), on
Windows and Linux.

    acdesign-live --aircraft aircraft.json --listen udpin:0.0.0.0:14555
    acdesign-live --aircraft aircraft.json --replay flight.tlog --speed 10
    acdesign-live --aircraft aircraft.json --replay flight.bin --speed 20 --start 600

then open http://127.0.0.1:8050. The aircraft file is described in
`monitor.Aircraft.from_json` (the model, battery, battery monitors, airspeed
scale and the .waypoints file). Mission Planner's MAVLink mirror (Ctrl-F,
MAVLink, UDP client to this laptop's port 14555, Write unticked: Mission
Planner keeps 14550 for itself) or SITL's UDP output feeds --listen.
docs/live.md has the field set-up.
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import numpy as np
from loguru import logger

from .bins import recent, rolling
from .monitor import Aircraft, LiveMonitor
from .sources import Replay, listen

# colours: the dataviz reference palette; measured is blue, the model orange
BLUE, ORANGE = "#2a78d6", "#eb6834"
INK, INK2, MUTED, GRID, SURFACE = "#0b0b0b", "#52514e", "#8a8984", "#e6e5e1", "#fcfcfb"
CRITICAL, GOOD = "#d03b3b", "#008300"
BAND = "rgba(235,104,52,0.16)"

CSS = f"""
html, body {{ height: 100%; }}
body {{ margin: 0; background: {SURFACE}; color: {INK}; font-family: system-ui, -apple-system, Segoe UI, sans-serif; }}
.wrap {{ height: 100vh; box-sizing: border-box; padding: 8px 12px; display: flex; flex-direction: column; gap: 8px; }}
.top {{ display: flex; flex-wrap: wrap; gap: 4px 16px; align-items: center; }}
.top h1 {{ font-size: 18px; margin: 0; }}
.muted {{ color: {INK2}; font-size: 13px; }}
.chips {{ display: flex; flex-wrap: wrap; gap: 6px; }}
.alarm {{ background: #fbe9e9; border-left: 4px solid {CRITICAL}; padding: 3px 8px; font-weight: 600; font-size: 13px; }}
.ok {{ background: #eaf5ea; border-left: 4px solid {GOOD}; padding: 3px 8px; font-size: 13px; }}
.main {{ flex: 1; min-height: 0; display: grid; grid-template-columns: 11fr 10fr; gap: 8px; }}
.col {{ min-height: 0; display: flex; flex-direction: column; gap: 8px; }}
.card {{ background: white; border: 1px solid {GRID}; border-radius: 6px; padding: 6px 10px; }}
.graph {{ flex: 1; min-height: 0; min-width: 0; padding: 6px 4px 2px 10px; display: flex; flex-direction: column; }}
.graph .g {{ flex: 1; min-height: 0; }}
.gt {{ font-size: 14px; font-weight: 600; }}
.gs {{ color: {INK2}; font-size: 12px; }}
.col > *, .main > * {{ min-width: 0; }}
.numbers {{ display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }}
.k {{ color: {INK2}; font-size: 13px; }}
.v {{ font-size: 30px; font-weight: 650; font-variant-numeric: tabular-nums; line-height: 1.15; }}
.v small {{ font-size: 15px; font-weight: 500; color: {INK2}; }}
.s {{ color: {INK2}; font-size: 13px; font-variant-numeric: tabular-nums; }}
.bad {{ color: {CRITICAL}; font-weight: 600; }}
@media (max-width: 900px), (max-height: 560px) {{
  .wrap {{ height: auto; }} .main {{ grid-template-columns: 1fr; }} .graph {{ height: 340px; flex: none; }}
}}
"""

GRAPHS = ("drag", "propulsion", "energy")


def _f(v, fmt="{:.1f}", none="-"):
    try:
        return none if v is None or not np.isfinite(v) else fmt.format(v)
    except TypeError:
        return none


def _style(fig, title, ytitle, xtitle="minutes from takeoff", subtitle=""):
    """The chart's look. Its title and subtitle go in layout.meta: the page
    shows them above the chart, and plotly puts the legend on top of the plot,
    making room for it."""
    fig.update_layout(
        meta=dict(title=title, subtitle=subtitle), margin=dict(l=56, r=12, t=8, b=40, autoexpand=True),
        paper_bgcolor="white", plot_bgcolor="white", font=dict(color=INK2, size=12), hovermode="x unified",
        uirevision="keep", legend=dict(orientation="h", y=1.02, yanchor="bottom", x=0, font=dict(size=12)),
    )  # fmt: skip
    fig.update_xaxes(title=xtitle, gridcolor=GRID, zeroline=False)
    fig.update_yaxes(title=ytitle, gridcolor=GRID, zeroline=False)
    return fig


def _t0(lt: dict) -> float:
    """Takeoff (the first airborne sample), else the first sample."""
    rep, state = lt.get("replay"), lt.get("state")
    if rep is not None and len(rep):
        return float(rep.t.iloc[0])
    return float(state.t.iloc[0]) if state is not None else 0.0


def _ratio_text(r: float) -> str:
    return f"{r:.2f} x model" if np.isfinite(r) else "-"


def _band(fig, x, lo, hi, likely, name, row=None, col=None):
    kw = dict(row=row, col=col) if row else {}
    fig.add_trace(dict(type="scatter", x=x, y=hi, mode="lines", line=dict(width=0), showlegend=False,
                       hoverinfo="skip"), **kw)  # fmt: skip
    fig.add_trace(dict(type="scatter", x=x, y=lo, mode="lines", line=dict(width=0), fill="tonexty", fillcolor=BAND,
                       name="model low-high", hoverinfo="skip"), **kw)  # fmt: skip
    fig.add_trace(dict(type="scatter", x=x, y=likely, mode="lines", line=dict(color=ORANGE, width=2), name=name), **kw)


def _yrange(fig, measured, lo, hi, pad=0.15):
    """A y range that holds the model band and the middle 90 % of the bins:
    a gust's bin may fall off the chart (its hover still shows it)."""
    meas = np.asarray(measured, float)
    meas = meas[np.isfinite(meas)]
    a = [np.nanmin(lo), np.nanmax(hi)] + ([np.percentile(meas, 5), np.percentile(meas, 95)] if len(meas) else [])
    y0, y1 = min(a), max(a)
    fig.update_yaxes(range=[y0 - pad * (y1 - y0), y1 + pad * (y1 - y0)])


BIN_MARKER = dict(size=7, color=BLUE, opacity=0.35)
TREND = 120.0  # s, the rolling median drawn through the bins


def drag_figure(lt: dict):
    import plotly.graph_objects as go

    fig = go.Figure()
    b = lt.get("bins")
    title = "Drag coefficient"
    if b is not None and len(b):
        m = (b.t - _t0(lt)) / 60
        lo, hi = np.minimum(b.cd_low, b.cd_high), np.maximum(b.cd_low, b.cd_high)
        _band(fig, m, lo, hi, b.cd_likely, "model (likely)")
        ratio = b.cd / b.cd_likely
        inr = b[b.cl_in_range]
        k = inr[inr.kind == "powered"]
        if len(k):
            fig.add_trace(go.Scatter(x=m[k.index], y=k.cd, mode="markers", name="powered, 10 s bins",
                                     marker=BIN_MARKER | dict(symbol="circle"), customdata=np.c_[ratio[k.index], k.cl],
                                     hovertemplate="%{y:.4f} (%{customdata[0]:.2f} x model) at CL %{customdata[1]:.2f}"))  # fmt: skip
            med = rolling(b[b.cl_in_range], "cd", TREND, kind="powered")
            fig.add_trace(go.Scatter(x=m[med.index], y=med, mode="lines", name=f"powered, {TREND / 60:.0f} min median",
                                     line=dict(color=BLUE, width=2.5), hovertemplate="%{y:.4f}"))  # fmt: skip
        k = inr[inr.kind == "glide"]
        if len(k):
            fig.add_trace(go.Scatter(x=m[k.index], y=k.cd, mode="markers", name="glide, motor off",
                                     marker=dict(symbol="diamond", size=9, color=BLUE, line=dict(color="white", width=1)),
                                     customdata=np.c_[ratio[k.index], k.cl],
                                     hovertemplate="%{y:.4f} (%{customdata[0]:.2f} x model) at CL %{customdata[1]:.2f}"))  # fmt: skip
        k = b[~b.cl_in_range]
        if len(k):
            fig.add_trace(go.Scatter(x=m[k.index], y=k.cd, mode="markers", name="outside the polar's CL range",
                                     marker=dict(symbol="x-thin", size=7, color=MUTED, line=dict(color=MUTED, width=1.5)),
                                     customdata=k.cl, hovertemplate="%{y:.4f} at CL %{customdata:.2f}"))  # fmt: skip
        _yrange(fig, inr.cd, lo, hi)
        r = recent(b, TREND)
        parts = [f"glides {_ratio_text(r['drag_glide'])}" if np.isfinite(r["drag_glide"]) else "",
                 f"powered {_ratio_text(r['drag_powered'])}" if np.isfinite(r["drag_powered"]) else ""]  # fmt: skip
        if any(parts):
            title += f" · last {TREND / 60:.0f} min: " + ", ".join(p for p in parts if p)
    sub = "glides measure it; powered, it is the propulsion model's thrust for the battery power"
    return _style(fig, title, "CD", subtitle=sub if b is not None and len(b) else "")


def propulsion_figure(lt: dict):
    import plotly.graph_objects as go

    fig = go.Figure()
    b = lt.get("bins")
    title = "Propulsion efficiency"
    if b is not None and len(b):
        p = b[b.eta.notna()]
        m = (p.t - _t0(lt)) / 60
        if len(p):
            lo, hi = np.minimum(p.eta_low, p.eta_high), np.maximum(p.eta_low, p.eta_high)
            _band(fig, m, lo, hi, p.eta_likely, "model (likely)")
            fig.add_trace(go.Scatter(x=m, y=p.eta, mode="markers", name="10 s bins", marker=BIN_MARKER,
                                     customdata=np.c_[p.eta / p.eta_likely, p.power],
                                     hovertemplate="%{y:.3f} (%{customdata[0]:.2f} x model), %{customdata[1]:.0f} W"))  # fmt: skip
            med = rolling(p, "eta", TREND)
            fig.add_trace(go.Scatter(x=m[med.index], y=med, mode="lines", name=f"{TREND / 60:.0f} min median",
                                     line=dict(color=BLUE, width=2.5), hovertemplate="%{y:.3f}"))  # fmt: skip
            _yrange(fig, p.eta, lo, hi)
        title += f" · last {TREND / 60:.0f} min: {_ratio_text(recent(b, TREND)['eta'])}"
    sub = "thrust power for the polar's drag over battery power, motor on"
    return _style(fig, title, "efficiency", subtitle=sub if b is not None and len(b) else "")


def _item_changes(t: np.ndarray, item: np.ndarray, h: np.ndarray):
    """(t, h, item) where the mission item changes to a new positive one."""
    item = np.asarray(item, float)
    ch = np.flatnonzero(np.r_[False, item[1:] != item[:-1]] & (item > 0))
    return t[ch], h[ch], item[ch].astype(int)


MAX_LABELLED, MAX_MARKED = 15, 30  # waypoint changes on a trace: labelled, marked at all (a mission looping fast)


def _waypoints(fig, x, h, items, marker, name=None, hover="item %{text}"):
    if len(x) == 0 or len(x) > MAX_MARKED:
        return
    labelled = len(x) <= MAX_LABELLED
    fig.add_trace(dict(type="scatter", x=x, y=h, mode="markers+text" if labelled else "markers",
                       text=[f"{i}" for i in items], textposition="top center", textfont=dict(size=11, color=INK2),
                       name=name or "waypoint", showlegend=name is not None, marker=marker, hovertemplate=hover),
                  row=2, col=1)  # fmt: skip


def energy_figure(lt: dict):
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots

    fig = make_subplots(rows=2, cols=1, shared_xaxes=True, row_heights=[0.6, 0.4], vertical_spacing=0.07)
    state, est, pred, ss = lt.get("state"), lt.get("estimate"), lt.get("prediction"), lt.get("soc_series")
    title = "Battery and height, flown and predicted"
    if state is not None and est is not None and ss is not None:
        t0 = _t0(lt)
        thin = lambda d, n=1500: d.iloc[:: max(len(d) // n, 1)]  # noqa: E731
        s = thin(ss)
        fig.add_trace(go.Scatter(x=(s.t - t0) / 60, y=100 * s.soc, mode="lines", name="flown", legendgroup="flown",
                                 line=dict(color=BLUE, width=2), customdata=s.mah,
                                 hovertemplate="%{y:.0f} %, %{customdata:,.0f} mAh drawn"), row=1, col=1)  # fmt: skip
        home_alt = float(lt["home"].alt[0])
        st = thin(state)
        fig.add_trace(go.Scatter(x=(st.t - t0) / 60, y=st.alt - home_alt, mode="lines", name="flown", legendgroup="flown",
                                 showlegend=False, line=dict(color=BLUE, width=2),
                                 hovertemplate="%{y:.0f} m"), row=2, col=1)  # fmt: skip
        now = (est["t"] - t0) / 60
        mah_now = float(ss.mah.iloc[-1])
        cap = 1000 * float(lt.get("capacity", np.nan))
        if "mission_item" in state:
            auto = state[state["mode"] == 10] if "mode" in state else state
            tc, hc, ic = _item_changes(auto.t.to_numpy(), auto.mission_item.to_numpy(), auto.alt.to_numpy() - home_alt)
            _waypoints(fig, (tc - t0) / 60, hc, ic, dict(size=8, color=INK2, symbol="diamond"), name="waypoint")
        if pred is not None and len(pred.track):
            tr = pred.track
            x = now + tr.t / 60
            mah = mah_now + cap * (float(tr.soc.iloc[0]) - tr.soc)
            name = "predicted (measured power)" if pred.basis == "measured" else "predicted (likely)"
            fig.add_trace(go.Scatter(x=x, y=100 * tr.soc, mode="lines", name=name, legendgroup="pred",
                                     line=dict(color=ORANGE, width=2, dash="dash"), customdata=mah,
                                     hovertemplate="%{y:.0f} %, %{customdata:,.0f} mAh drawn"), row=1, col=1)  # fmt: skip
            fig.add_trace(go.Scatter(x=x, y=tr.h - home_alt, mode="lines", name="predicted", legendgroup="pred",
                                     showlegend=False, line=dict(color=ORANGE, width=2, dash="dash"),
                                     hovertemplate="%{y:.0f} m"), row=2, col=1)  # fmt: skip
            tc, hc, ic = _item_changes(tr.t.to_numpy(), tr["item"].to_numpy(), tr.h.to_numpy() - home_alt)
            _waypoints(fig, now + tc / 60, hc, ic, dict(size=8, color="white", symbol="diamond",
                                                         line=dict(color=INK2, width=1.5)), hover="item %{text} (predicted)")
            end_soc, end_mah = 100 * float(tr.soc.iloc[-1]), float(mah.iloc[-1])
            fig.add_annotation(x=float(x.iloc[-1]), y=end_soc, text=f"{end_soc:.0f} % · {end_mah:,.0f} mAh",
                               showarrow=False, xanchor="right", yanchor="bottom", font=dict(color=INK, size=12),
                               row=1, col=1)  # fmt: skip
        fig.add_annotation(x=now, y=100 * est["soc_count"], text=f"{100 * est['soc_count']:.0f} % · {mah_now:,.0f} mAh",
                           showarrow=False, xanchor="left", yanchor="bottom", font=dict(color=INK, size=12),
                           row=1, col=1)  # fmt: skip
        fig.add_hline(y=100 * lt["reserve"], line=dict(color=CRITICAL, width=1, dash="dot"), row=1, col=1,
                      annotation_text="reserve", annotation_font_color=INK2, annotation_position="bottom left")  # fmt: skip
        for row in (1, 2):
            fig.add_vline(x=now, line=dict(color=MUTED, width=1), row=row, col=1)
    _style(fig, title, "")
    fig.update_layout(hovermode="x unified")
    fig.update_yaxes(title="battery %", row=1, col=1)
    fig.update_yaxes(title="height m", row=2, col=1)
    fig.update_xaxes(title=None, row=1, col=1)
    return fig


def figures(lt: dict) -> dict:
    """The page's charts from the monitor's latest."""
    return dict(drag=drag_figure(lt), propulsion=propulsion_figure(lt), energy=energy_figure(lt))


def _wind_line(wind: str | None) -> list:
    """A card's line saying its numbers are not in a wind measured now."""
    from dash import html

    return [html.Div(f"no wind estimate now: in {wind}", className="s bad")] if wind else []


def best_card(lt: dict):
    from dash import html

    est, pred = lt.get("estimate"), lt.get("prediction")
    b = pred.best if pred is not None else {}
    if est is None or not b:
        return [html.Div("Best airspeed", className="k"), html.Div("-", className="v"),
                html.Div("waiting for the first prediction", className="s")]  # fmt: skip
    kind, item = b.get("leg_kind"), b.get("leg_item", -1)
    if kind in ("Loiter", "Pattern") or ("leg_eas" not in b and "home_eas" not in b):
        label, key, sub = "Best airspeed on this loiter (least power)", "endurance", f"{_f(b.get('endurance_power'), '{:.0f}')} W"
    elif "leg_eas" in b and item > 0:
        label, key, sub = f"Best airspeed to waypoint {item}", "leg", None
    else:
        label, key, sub = "Best airspeed home", "home" if "home_eas" in b else "leg", None
    eas = b.get(f"{key}_eas", np.nan)
    lines = [f"flying {est['eas']:.1f} m/s EAS now"]
    if key != "endurance":
        gs, whkm = b.get(f"{key}_ground", np.nan), b.get(f"{key}_wh_per_km", np.nan)
        lines.append(f"ground speed {_f(gs)} m/s at it · {_f(whkm, '{:.2f}')} Wh/km")
        dist = b.get("leg_distance", np.nan) if key == "leg" else est["distance"]
        if np.isfinite(dist) and np.isfinite(gs) and gs > 0:
            lines.append(f"{dist / 1000:.2f} km to go, {dist / gs / 60:.1f} min at it")
    else:
        lines.append(f"draws {sub} at the likely end")
    extra = f"endurance {_f(b.get('endurance_eas'))} · stall {_f(b.get('stall_eas'))} m/s EAS"
    if not b.get("polar_range", True):
        extra += " · outside the polar's CL range"
    lines.append(extra)
    return [html.Div(label, className="k"), html.Div([f"{_f(eas)} ", html.Small("m/s EAS")], className="v"),
            *[html.Div(x, className="s") for x in lines], *_wind_line(b.get("wind"))]  # fmt: skip


def mission_card(lt: dict):
    from dash import html

    est, pred, ss = lt.get("estimate"), lt.get("prediction"), lt.get("soc_series")
    if est is None or pred is None or not len(pred.summary):
        return [html.Div("Mission", className="k"), html.Div("-", className="v"),
                html.Div("waiting for the first prediction", className="s")]  # fmt: skip
    sm = pred.summary.set_index("end")
    lk = sm.loc[pred.basis] if pred.basis in sm.index else sm.iloc[0]
    cap = 1000 * float(lt.get("capacity", np.nan))
    mah_now = float(ss.mah.iloc[-1]) if ss is not None else np.nan
    mah_end = lambda r: mah_now + cap * (est["soc_count"] - r.soc_end)  # noqa: E731
    ends = [sm.loc[e] for e in ("low", "high") if e in sm.index]
    rng = f"model low-high {min(100 * r.soc_end for r in ends):.0f}-{max(100 * r.soc_end for r in ends):.0f} %" if ends else ""
    done = {"mission complete": "landing", "max_time reached": "the prediction's horizon"}.get(
        lk.reason, f"the end ({lk.reason})")
    pnr = lk.pnr_minutes
    pnr_txt = "past the point of no return" if pnr == 0 else (
        "no point of no return before the end" if np.isinf(pnr) else f"point of no return in {pnr:.0f} min")  # fmt: skip
    basis = []
    if pred.basis == "measured":
        basis = [html.Div(f"at the power measured so far, {lk.power_scale:.2f} x model (likely: "
                          f"{100 * sm.loc['likely'].soc_end:.0f} %)", className="s")]  # fmt: skip
    return [
        html.Div(f"Battery at {done}, in {lk.minutes_left:.0f} min", className="k"),
        html.Div([f"{100 * lk.soc_end:.0f} % ", html.Small(rng)], className="v"),
        *basis,
        html.Div(f"{mah_end(lk):,.0f} mAh drawn in all · {mah_end(lk) - mah_now:,.0f} still to draw", className="s"),
        html.Div(f"{lk.margin_wh:+.1f} Wh over the reserve", className="bad" if lk.margin_wh < 0 else "s"),
        html.Div(pnr_txt, className="bad" if np.isfinite(pnr) and pnr < 5 else "s"),
        *_wind_line(pred.wind),
    ]  # fmt: skip


def make_app(monitor: LiveMonitor, refresh: float = 2.0):
    from dash import Dash, Input, Output, dcc, html

    app = Dash(__name__, title="acdesign live", update_title=None, serve_locally=True)
    app.index_string = app.index_string.replace("</head>", f"<style>{CSS}</style></head>")
    src = monitor.source
    def graph(k):
        return html.Div(className="card graph", children=[
            html.Div(id=f"{k}-title", className="gt"), html.Div(id=f"{k}-sub", className="gs"),
            html.Div(className="g", children=dcc.Graph(id=k, style=dict(height="100%", width="100%"), responsive=True,
                                                       config=dict(displaylogo=False, displayModeBar=False))),
        ])  # fmt: skip

    app.layout = html.Div(className="wrap", children=[
        html.Div(className="top", children=[
            html.H1("acdesign live"),
            html.Span(f"{getattr(src, 'name', '')} · read only", className="muted"),
            html.Span(f"placeholder {', '.join(monitor.ac.unconfirmed)}" if monitor.ac.unconfirmed else "",
                      className="s bad"),
            html.Span(id="link", className="muted"),
            html.Div(id="alarms", className="chips"),
        ]),
        html.Div(className="main", children=[
            html.Div(className="col", children=[graph("drag"), graph("propulsion")]),
            html.Div(className="col", children=[
                html.Div(className="numbers", children=[html.Div(id="best", className="card"),
                                                        html.Div(id="mission", className="card")]),
                graph("energy"),
            ]),
        ]),
        dcc.Interval(id="tick", interval=int(refresh * 1000)),
    ])  # fmt: skip

    outputs = [Output(k, "children") for k in ("link", "alarms", "best", "mission")]
    outputs += [Output(k, "figure") for k in GRAPHS]
    outputs += [Output(f"{k}-{part}", "children") for k in GRAPHS for part in ("title", "sub")]

    @app.callback(*outputs, Input("tick", "n_intervals"))
    def refresh_page(_):
        lt = monitor.latest
        est, pred = lt.get("estimate"), lt.get("prediction")
        age = getattr(src, "last_message_age", None)
        link = f"last message {_f(age, '{:.1f}')} s ago" if age is not None else ""
        if isinstance(src, Replay):
            link = f"replay at {src.speed or 'max'}x: {src.clock / 60:.1f} of {src.duration / 60:.1f} min"
            link += " (finished)" if src.done else ""
        if est is not None:
            link += f" · {est['mode']}, item {est['mission_item']}"
        if pred is not None and est is not None:
            link += f" · prediction {est['t'] - pred.t:.0f} s old"
        alarms = [html.Div(a, className="alarm") for a in lt.get("alarms", [])]
        alarms += [html.Div(f"error: {e}", className="alarm") for e in lt.get("errors", [])[-2:]]
        if not alarms:
            alarms = [html.Div(lt.get("status", ""), className="ok")]
        f = figures(lt)
        titles = [f[k].layout.meta[part] for k in GRAPHS for part in ("title", "subtitle")]
        return [link, alarms, best_card(lt), mission_card(lt)] + [f[k] for k in GRAPHS] + titles

    return app


def build_source(args):
    if args.listen:
        if args.record:
            args.record.parent.mkdir(parents=True, exist_ok=True)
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
    ap.add_argument("--host", default="127.0.0.1", help="the page's address (0.0.0.0 to serve other machines)")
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
    est, pred = lt.get("estimate"), lt.get("prediction")
    if est is None:
        return lt.get("status", "")
    wind = f"{est['wind_speed']:.1f} from {est['wind_from']:.0f}" if np.isfinite(est["wind_speed"]) else "not measured"
    out = [f"t {est['t']:.0f} s {est['mode']} item {est['mission_item']}: {est['height']:.0f} m, EAS {est['eas']:.1f}, "
           f"wind {wind}, load {est['power_load']:.0f} W, "
           f"used {est['energy_net']:.1f} Wh, SoC {100 * est['soc_count']:.0f} %"]  # fmt: skip
    b = lt.get("bins")
    if b is not None and len(b):
        r = recent(b, 60)
        out.append(f"  last minute against the model: drag glides {_f(r['drag_glide'], '{:.2f}')}, powered "
                   f"{_f(r['drag_powered'], '{:.2f}')}; propulsion efficiency {_f(r['eta'], '{:.2f}')}")  # fmt: skip
    if pred is not None and len(pred.summary):
        for r in pred.summary.itertuples():
            out.append(f"  {r.end:8s} SoC at end {100 * r.soc_end:.0f} % ({r.margin_wh:+.1f} Wh over reserve), "
                       f"{r.minutes_left:.1f} min left, no return "
                       + ("before the end" if np.isinf(r.pnr_minutes) else f"in {r.pnr_minutes:.1f} min") + f" ({r.reason})")  # fmt: skip
        b = pred.best
        if "leg_eas" in b:
            out.append(f"  best airspeed to item {b.get('leg_item')}: {b['leg_eas']:.1f} m/s EAS")
    for a in lt.get("alarms", []):
        out.append(f"  ALARM {a}")
    return "\n".join(out)


if __name__ == "__main__":
    main()

