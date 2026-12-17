import marimo

__generated_with = "0.26.0"
app = marimo.App(width="medium", app_title="MACE0: the performance model at a glance")


@app.cell
def _():
    import sys

    import marimo as mo
    import numpy as np
    import pandas as pd
    import plotly.graph_objects as go
    from loguru import logger
    from plotly.subplots import make_subplots

    HERE = mo.notebook_dir()
    sys.path.insert(0, str(HERE))
    logger.remove()
    logger.add(sys.stderr, level="ERROR")

    from mace0_model import (CHECK_LOGS, DIAMETER, FIT_LOGS, FOLDED_GLIDE_LOGS, LOGS, N_PROPS, OUT, SOLAR,
                             log_windows, predicted_model)  # fmt: skip
    from mace0_replay import state_of

    from acdesign.atmosphere import ISA_RHO0
    from acdesign.flightlog import steady_samples
    from acdesign.mission.battery import Battery
    from acdesign.mission.environment import MissionEnvironment, Site
    from acdesign.mission.replay import airborne, log_utc, replay, replay_environment
    from acdesign.mission.simulator import SimSettings, Simulator
    from acdesign.mission.waypoints import Goto, Loiter, Pattern, SetSpeed, Takeoff
    from acdesign.performance.fit import compare, glide_points, model_from_flight
    from acdesign.performance.model import ENDS, PerformanceModel

    SWEEP, PRED, FLIGHT, HYBRID, DATA, KENYA, SUN, GREY = (
        "#222222", "#1f6fb4", "#e07b39", "#3a9d5d", "#7b4fc9", "#c0392b", "#d4a017", "#8c8c8c",
    )  # fmt: skip
    NAMES = {"predicted": "Predicted model", "flight": "Flight model", "hybrid": "Hybrid model"}
    COLOURS = {"predicted": PRED, "flight": FLIGHT, "hybrid": HYBRID}

    def style(fig, title=None, height=460):
        fig.update_layout(
            template="simple_white", height=height, hovermode="closest",
            title=dict(text=title, x=0.01, font=dict(size=15)) if title else None,
            margin=dict(l=60, r=20, t=60 if title else 30, b=110),
            legend=dict(orientation="h", x=0, y=-0.14, yanchor="top"),
        )  # fmt: skip
        fig.update_xaxes(showgrid=True, gridcolor="#ececec")
        fig.update_yaxes(showgrid=True, gridcolor="#ececec")
        return fig

    def band(fig, x, likely, low, high, colour, name, row=None, col=None, dash=None, opacity=0.15, legend=True):
        """A likely line with a shaded low-high band behind it."""
        rgb = tuple(int(colour[i : i + 2], 16) for i in (1, 3, 5))
        kw = dict(row=row, col=col) if row else {}
        fig.add_trace(go.Scatter(x=x, y=high, mode="lines", line=dict(width=0), showlegend=False, hoverinfo="skip",
                                 legendgroup=name), **kw)  # fmt: skip
        fig.add_trace(go.Scatter(x=x, y=low, mode="lines", line=dict(width=0), fill="tonexty", showlegend=False,
                                 fillcolor=f"rgba({rgb[0]},{rgb[1]},{rgb[2]},{opacity})", hoverinfo="skip",
                                 legendgroup=name), **kw)  # fmt: skip
        fig.add_trace(go.Scatter(x=x, y=likely, mode="lines", name=name, legendgroup=name, showlegend=legend,
                                 line=dict(color=colour, width=2.5, dash=dash)), **kw)  # fmt: skip
        return fig

    def binned_median(x, y, edges):
        """Median and quartiles of y in bins of x (bins with three or more points)."""
        d = pd.DataFrame(dict(x=np.asarray(x), y=np.asarray(y))).dropna()
        d["bin"] = pd.cut(d.x, edges)
        g = d.groupby("bin", observed=True)
        out = g.agg(n=("y", "size"), x=("x", "median"), y=("y", "median"),
                    q25=("y", lambda v: v.quantile(0.25)), q75=("y", lambda v: v.quantile(0.75)))  # fmt: skip
        return out[out.n >= 3].reset_index(drop=True)

    def data_trace(b, name, colour, symbol="circle", showlegend=True):
        err = dict(type="data", symmetric=False, array=b.q75 - b.y, arrayminus=b.y - b.q25, color=colour, thickness=1)
        return go.Scatter(x=b.x, y=b.y, mode="markers", name=name, error_y=err, showlegend=showlegend,
                          marker=dict(size=9, color=colour, symbol=symbol, line=dict(color="white", width=1)))  # fmt: skip

    G = 9.80665

    def rescale_windows(w, r):
        """Steady windows with their airspeed multiplied by r (an array, one per window)."""
        w = w.copy()
        for c in ("tas", "eas", "dVdt"):
            w[c] = w[c] * r
        w["edot"] = G * w.climb + w.tas * w.dVdt
        w["airspeed_scale"] = w.airspeed_scale * r
        return w

    def rescale_state(state, r):
        """A flight_state with its airspeed multiplied by r."""
        state = state.copy()
        for c in ("tas", "eas", "airspeed_scale"):
            state[c] = state[c] * r
        return state

    def cumulative(t, y):
        """Running trapezoidal integral of y over t (same units as y times t)."""
        y = np.nan_to_num(np.asarray(y, float))
        return np.r_[0.0, np.cumsum((y[1:] + y[:-1]) / 2 * np.diff(np.asarray(t, float)))]

    return (
        Battery, CHECK_LOGS, COLOURS, DATA, DIAMETER, FOLDED_GLIDE_LOGS, N_PROPS,
        model_from_flight, rescale_state, rescale_windows, steady_samples, ENDS, FIT_LOGS, FLIGHT, GREY, Goto, HYBRID, ISA_RHO0, KENYA, LOGS,
        Loiter, MissionEnvironment, NAMES, OUT, PRED, Pattern, PerformanceModel, SOLAR, SUN, SWEEP, SetSpeed,
        SimSettings, Simulator, Site, Takeoff, airborne, band, binned_median, compare, cumulative, data_trace,
        glide_points, go, log_utc, log_windows, make_subplots, mo, np, pd, predicted_model, replay,
        replay_environment, state_of, style, HERE,
    )  # fmt: skip


@app.cell
def _(mo):
    mo.md(r"""
    # MACE0: the performance model at a glance

    How the pieces of the performance work fit together, shown on MACE0, the one
    aircraft with both a prediction and flight logs.

    - **Prediction**: the full pipeline. AVL gives the trim and the induced drag, the
      UIUC polars give the profile drag of each panel, the `DragItem`s add the bodies
      and junctions, and the propeller and motor model turns thrust into battery
      power. It is slow (AVL), so it is run as airspeed sweeps (`airspeed_sweep_*.csv`).
    - **Performance model** (`PerformanceModel`): a drag polar plus a propulsion map
      (and the solar cells), at low, likely and high ends, with no AVL inside. It is
      what the simulator and the live tool call. It can be made three ways:
        - **predicted model**: fitted to the prediction's sweeps alone;
        - **flight model**: fitted to the flight logs alone (the glides with the props
          folded give the polar, the powered windows the propulsion);
        - **hybrid model**: the predicted polar with the propulsion fitted to the logs.
          This is the MACE0 model accepted for the mission work.
    - **Flight data**: steady 8 s windows cut from the ArduPilot logs, gliding or
      under steady power, with the airspeed scale chosen below applied.

    The flight and hybrid models are fitted on the three UK logs (`mace_02_*`).
    `kenya_1` (1800 m) is a check log: it took no part in any fit.
    """)
    return


@app.cell
def _(mo):
    mo.mermaid("""
    flowchart LR
        G[Geometry<br/>Aircraft, Wing] --> AVL[AVL<br/>trim, induced drag]
        P[UIUC polars] --> D[Drag build-up<br/>profile + items]
        AVL --> D
        D --> SW[Prediction<br/>airspeed sweeps]
        PR[Prop + motor] --> SW
        SW -->|model_from_prediction| PM[Predicted model]
        L[Flight logs<br/>.bin / .tlog / MAVLink] --> W[Steady windows<br/>glides, powered]
        W -->|model_from_flight| FM[Flight model]
        PM -->|polar| HM[Hybrid model]
        W -->|propulsion| HM
        HM --> SIM[Simulator<br/>missions, Monte Carlo]
        HM --> LIVE[Live tool]
        ENV[Atmosphere, wind,<br/>sun, forecasts] --> SIM
        BAT[Battery] --> SIM
    """)
    return


@app.cell
def _(HERE, OUT, PerformanceModel, SOLAR, mo, pd, predicted_model):
    sweep = pd.read_csv(HERE / "airspeed_sweep_sl.csv")
    predicted = predicted_model()
    saved_models = {}
    for _key in ("flight", "hybrid"):
        _path = OUT / f"mace0_{_key}.json"
        if _path.exists():
            _m = PerformanceModel.load(_path)
            _m.solar = _m.solar or SOLAR
            saved_models[_key] = _m
    mass, S, chord = predicted.mass, predicted.S, predicted.chord
    mo.md(f"Mass {mass} kg, wing area {S:.3f} m², chord {chord:.3f} m.")
    return chord, mass, predicted, S, saved_models, sweep


@app.cell
def _(CHECK_LOGS, FIT_LOGS, LOGS, log_windows, mo, pd):
    _missing = [n for n in FIT_LOGS + CHECK_LOGS if not (LOGS / n).exists()]
    have_logs = not _missing
    windows_est, est_scale, max_power = None, {}, None
    if have_logs:
        with mo.status.spinner("Reading the logs and cutting steady windows (cached after the first time)"):
            _w = {n: log_windows(n) for n in FIT_LOGS + CHECK_LOGS}
        windows_est = {n: (_w[n][0], _w[n][1]) for n in _w}
        est_scale = {n: float(_w[n][2]["airspeed_scale"]) for n in _w}
        max_power = max(_w[n][2]["max_power"] for n in FIT_LOGS)
        _info = pd.DataFrame([dict(log=n, glide_windows=len(_w[n][0]), powered_windows=len(_w[n][1]),
                                   density=round(float(_w[n][1].rho.median()), 3),
                                   wind_triangle_scale=round(est_scale[n], 3), wind_triangle_rms=round(_w[n][2]["wind_triangle_rms"], 2),
                                   used_for="fit" if n in FIT_LOGS else "check") for n in _w])  # fmt: skip
        mo.output.replace(_info)
    else:
        mo.output.replace(mo.md(f"**MACE0 logs not found in {LOGS}** ({', '.join(_missing)}): set `MACE0_LOGS` in "
                                "`.env`. The flight-data sections are skipped; the mission at the end runs on the "
                                "saved models."))  # fmt: skip
    return est_scale, have_logs, max_power, windows_est


@app.cell
def _(have_logs, mo):
    scale_mode = mo.ui.radio(options=["Each log's wind-triangle estimate", "One value for every log"],
                             value="Each log's wind-triangle estimate", label="Airspeed scale")  # fmt: skip
    scale_value = mo.ui.slider(0.94, 1.10, step=0.005, value=1.0, show_value=True, debounce=True,
                               label="True over logged airspeed, for every log")  # fmt: skip
    _out = mo.vstack([
        mo.md(r"""
    ## The airspeed scale

    The logged airspeed is ArduPilot's, with the `ARSPD_RATIO` (2.2216) that the
    autocal set in a loiter during the test campaign; the pitot is on the nose of the
    central pod, out of the propwash and away from the wing. The wind triangle on each
    log (GPS ground velocity = scale x airspeed along the heading + wind) says the
    logged airspeed reads 3-7% low; with a wind that changes with height or within a
    minute it says the same (`docs/plans/mission-model.md`). With the autocal behind
    it, a scale of 1 is just as plausible.

    The scale matters most for drag: CL goes with the inverse square of it and CD with
    about the inverse cube. Choose it here; the flight data, the flight and hybrid
    models (refitted to the rescaled windows, about 2 s) and everything below follow.
    The prediction and the predicted model do not depend on it.
    """),
        scale_mode,
        scale_value,
    ])  # fmt: skip
    mo.output.replace(_out if have_logs else None)
    return scale_mode, scale_value


@app.cell
def _(
    CHECK_LOGS, FIT_LOGS, FOLDED_GLIDE_LOGS, est_scale, have_logs, np, pd, rescale_windows, scale_mode, scale_value,
    windows_est,
):
    def scale_of(log):
        """The airspeed scale in use for a log."""
        return est_scale[log] if scale_mode.value.startswith("Each") else scale_value.value

    glides = folded_glides = powered_fit = powered_check = None
    if have_logs:
        def _scaled(names, i):
            parts = [rescale_windows(windows_est[n][i], np.full(len(windows_est[n][i]), scale_of(n) / est_scale[n]))
                     for n in names if len(windows_est[n][i])]  # fmt: skip
            return pd.concat(parts, ignore_index=True)

        glides = _scaled(FIT_LOGS, 0)  # every glide: their median power is the electronics with the motor off
        folded_glides = glides[glides.log.isin(FOLDED_GLIDE_LOGS)].reset_index(drop=True)
        powered_fit = _scaled(FIT_LOGS, 1)
        powered_check = _scaled(CHECK_LOGS, 1)
    return folded_glides, glides, powered_check, powered_fit, scale_of


@app.cell
def _(
    DIAMETER, FOLDED_GLIDE_LOGS, N_PROPS, SOLAR, glides, have_logs, max_power, mo, model_from_flight, powered_fit,
    predicted, saved_models,
):
    models = {"predicted": predicted}
    if have_logs:
        with mo.status.spinner("Fitting the flight and hybrid models at this airspeed scale"):
            _common = dict(mass=predicted.mass, S=predicted.S, chord=predicted.chord, cl_max=predicted.cl_max,
                           n_props=N_PROPS, diameter=DIAMETER, max_power=max_power,
                           off_power=float(glides.power_prop.median()))  # fmt: skip
            models["flight"] = model_from_flight(glides[glides.log.isin(FOLDED_GLIDE_LOGS)], powered_fit,
                                                 "MACE0 flight", **_common)  # fmt: skip
            models["hybrid"] = model_from_flight(glides, powered_fit, "MACE0 hybrid", polars=predicted.polars,
                                                 **_common)  # fmt: skip
        for _m in models.values():
            _m.solar = _m.solar or SOLAR
    else:
        models.update(saved_models)
    _f, _h = models.get("flight"), models.get("hybrid")
    _rows = []
    if _f is not None:
        _rows.append(f"flight model CD0 {_f.polars['likely'].cd0:.4f}, k {_f.polars['likely'].k:.4f}, "
                     f"efficiency {_f.propulsion['likely'].efficiency:.2f}")  # fmt: skip
    if _h is not None:
        _rows.append(f"hybrid model efficiency {_h.propulsion['likely'].efficiency:.2f}")
    mo.md("Likely ends: " + "; ".join(_rows) if _rows else "Only the predicted model is available.")
    return (models,)


@app.cell
def _(mo):
    mo.md(r"""
    ## 1. Lift over drag against airspeed

    Everything at sea-level ISA, against equivalent airspeed (EAS). CL and CD depend on
    EAS, not on the density, so the glides from any log sit on the same axes. The
    shaded bands are each model's low-high range.

    **Only the folded-prop glides.** Only the last glide flight, `mace_02_glides_crash`
    (September, ESC brake set), had the props folded. On every other flight they
    freewheeled in the glides, which adds drag (about 0.006-0.007 in CD,
    `docs/mace0_flight_test_review.md`), so those glides are left out here: the airframe's
    polar is what the plots are about. The powered windows of those flights stay in
    section 2, where the props are driving.

    **What the points are.** A glide is not averaged as a whole. `steady_windows` cuts
    each glide into 8 s windows (after 2 s to settle; wings within 15° of level; a window
    whose airspeed varies by more than 1 m/s rms is dropped), and each window gives one
    point: its mean airspeed, and its drag from the energy rate, the slope of a
    straight-line fit of height and of airspeed over the 8 s. A long glide gives several
    points, at different airspeeds if the airspeed drifts. The small dots are the
    windows; the big markers are the median of the windows in each 1 m/s bin of EAS, the
    bars their quartiles. The flight model's polar is fitted to these windows; its
    propulsion to the powered windows of all three UK logs.

    The hybrid model's polar *is* the predicted model's, so the two share one curve.
    """)
    return


@app.cell
def _(
    COLOURS, DATA, ENDS, ISA_RHO0, NAMES, SWEEP, band, binned_median, chord, data_trace, folded_glides, glide_points,
    go, have_logs, make_subplots, mass, mo, models, np, S, style, sweep,
):
    mo.stop(not have_logs)
    V = np.arange(9.0, 24.01, 0.25)
    level = {k: {e: m.operate(V, ISA_RHO0, end=e) for e in ENDS} for k, m in models.items()}
    _s = sweep[sweep.cd.notna()]

    _fig = make_subplots(rows=1, cols=2, horizontal_spacing=0.1,
                         subplot_titles=("L/D against equivalent airspeed", "Drag polar: CD against CL"))  # fmt: skip
    band(_fig, _s.u, _s.cl / _s.cd, _s.cl / _s.cd_high, _s.cl / _s.cd_low, SWEEP, "Prediction (AVL + build-up)", 1, 1)
    band(_fig, _s.cl, _s.cd, _s.cd_low, _s.cd_high, SWEEP, "Prediction (AVL + build-up)", 1, 2, legend=False)
    for _k in ("predicted", "flight"):
        _l = level[_k]
        _name = "Predicted model (= hybrid polar)" if _k == "predicted" else NAMES[_k] + " (folded glides)"
        _ld_m = {e: _l[e]["cl"] / _l[e]["cd"] for e in ENDS}
        band(_fig, V, _ld_m["likely"], _ld_m["high"], _ld_m["low"], COLOURS[_k], _name, 1, 1, dash="dash")
        band(_fig, _l["likely"]["cl"], _l["likely"]["cd"], _l["low"]["cd"], _l["high"]["cd"], COLOURS[_k], _name,
             1, 2, dash="dash", legend=False)  # fmt: skip
    _g = folded_glides
    _gp = glide_points(_g, mass, S, chord)
    _ld = _gp.cl / _gp.cd
    _name = f"Glide windows, props folded ({len(_g)})"
    _fig.add_trace(go.Scatter(x=_g.eas, y=_ld, mode="markers", name=_name, legendgroup=_name,
                              marker=dict(size=4, color=DATA, opacity=0.35)), row=1, col=1)  # fmt: skip
    _fig.add_trace(data_trace(binned_median(_g.eas, _ld, np.arange(8.5, 25, 1.0)), "Glides, binned", DATA),
                   row=1, col=1)  # fmt: skip
    _fig.add_trace(go.Scatter(x=_gp.cl, y=_gp.cd, mode="markers", showlegend=False, legendgroup=_name,
                              marker=dict(size=4, color=DATA, opacity=0.35)), row=1, col=2)  # fmt: skip
    _fig.add_trace(data_trace(binned_median(_gp.cl, _gp.cd, np.arange(0.1, 0.9, 0.05)), "", DATA, showlegend=False),
                   row=1, col=2)  # fmt: skip
    _fig.update_xaxes(title="EAS (m/s)", range=[8.5, 24.5], row=1, col=1)
    _fig.update_yaxes(title="L/D", range=[0, 25], row=1, col=1)
    _fig.update_xaxes(title="CL", range=[0.05, 0.9], row=1, col=2)
    _fig.update_yaxes(title="CD", range=[0, 0.08], row=1, col=2)
    style(_fig, "Glide windows (8 s each)", height=540)
    return V, level


@app.cell
def _(mo):
    mo.md(r"""
    ### The same glides by three ways of getting the drag

    The windows above take CD from the **energy rate** (height and airspeed, no angle of
    attack). `mace0_flight_comparison_m.py` takes it from the **accelerometers**: with the
    motor off the aerodynamic force is m times the specific force, rotated into wind axes
    with an angle of attack from the **vane** or from the **kinematics** (EKF velocity less
    EKF wind). The three do not agree even at one airspeed scale, and the comparison
    notebook's "agrees with the prediction" is the vane result, at CL 0.15-0.40. Here they
    share the airspeed scale chosen above (set it to 1 to see the comparison notebook's
    case), the prediction and the flight model, September's folded-prop glides throughout.

    - **Energy windows**: the 8 s windows of section 1.
    - **Energy, every sample**: the same energy balance (`sink_coefficients`) on the
      10 Hz samples, CL taken as the weight over qS. Rising or sinking air goes straight
      into it, so it is noisy where the sink rate is small (slow flight).
    - **Accelerometer + vane** and **accelerometer + kinematic α**: `glide_coefficients`.

    The windows are mostly slow flight, so a ratio summed over all of them is mostly a
    CL > 0.4 result; the table splits cruise from slow.
    """)
    return


@app.cell
def _(
    DATA, FLIGHT, FOLDED_GLIDE_LOGS, GREY, HYBRID, ISA_RHO0, KENYA, S, SWEEP, binned_median, chord, folded_glides,
    glide_points, go, have_logs, level, make_subplots, mass, mo, np, pd, scale_of, style,
):
    mo.stop(not have_logs)
    import flight_measurements as _fm

    mo.stop(bool(_fm.missing_files()),
            mo.md(f"The extracted flight samples are not in {_fm.data_dir()} (missing "
                  f"{', '.join(_fm.missing_files())}): the comparison of drag methods is skipped."))  # fmt: skip
    _gs = _fm.load()["glides"]
    _gs = _gs[_gs.flight == "Sep"].reset_index(drop=True)
    _cal = _fm.Calibration(mass=mass, rho=ISA_RHO0, pitot_scale=scale_of(FOLDED_GLIDE_LOGS[0]))
    _gw = glide_points(folded_glides, mass, S, chord)
    _sink = _fm.sink_coefficients(_gs, S, _cal)
    _vane = _fm.glide_coefficients(_gs, S, "vane", _cal)
    _kin = _fm.glide_coefficients(_gs, S, "kinematic", _cal)
    methods = {
        "Energy, 8 s windows": (_gw.cl, _gw.cd, DATA, "circle"),
        "Energy, every sample": (_sink.CL, _sink.CD, GREY, "square"),
        "Accelerometer + vane α": (_vane.CL, _vane.CD, KENYA, "diamond"),
        "Accelerometer + kinematic α": (_kin.CL, _kin.CD, HYBRID, "triangle-up"),
    }
    _pk = level["predicted"]["likely"]
    _order = np.argsort(_pk["cl"])
    _pcl, _pcd = np.asarray(_pk["cl"])[_order], np.asarray(_pk["cd"])[_order]
    _fk = level["flight"]["likely"]
    _fo = np.argsort(_fk["cl"])
    _fcl, _fcd = np.asarray(_fk["cl"])[_fo], np.asarray(_fk["cd"])[_fo]

    def _pred(cl):
        return np.interp(cl, _pcl, _pcd, left=np.nan, right=np.nan)

    _edges = np.arange(0.1, 0.801, 0.1)
    _fig = make_subplots(rows=2, cols=1, shared_xaxes=True, row_heights=[0.68, 0.32], vertical_spacing=0.05)
    _fig.add_trace(go.Scatter(x=_pcl, y=_pcd, mode="lines", name="Predicted model (= hybrid polar)",
                              line=dict(color=SWEEP, width=2.5)), row=1, col=1)  # fmt: skip
    _fig.add_trace(go.Scatter(x=_fcl, y=_fcd, mode="lines", name="Flight model (energy windows)",
                              line=dict(color=FLIGHT, width=2.5, dash="dash")), row=1, col=1)  # fmt: skip
    _rows = []
    for _name, (_cl, _cd, _c, _sym) in methods.items():
        _cl, _cd = np.asarray(_cl, float), np.asarray(_cd, float)
        _ok = np.isfinite(_cl) & np.isfinite(_cd) & (_cl > 0.1) & (_cl < 0.8)
        _cl, _cd = _cl[_ok], _cd[_ok]
        _b = binned_median(_cl, _cd, _edges)
        _fig.add_trace(go.Scatter(x=_b.x, y=_b.y, mode="lines+markers", name=_name,
                                  error_y=dict(type="data", symmetric=False, array=_b.q75 - _b.y,
                                               arrayminus=_b.y - _b.q25, color=_c, thickness=1),
                                  line=dict(color=_c, width=1.5),
                                  marker=dict(size=9, color=_c, symbol=_sym, line=dict(color="white", width=1))),
                       row=1, col=1)  # fmt: skip
        _fig.add_trace(go.Scatter(x=_b.x, y=_b.y - _pred(_b.x), mode="lines+markers", showlegend=False,
                                  line=dict(color=_c, width=1.5), marker=dict(size=8, color=_c, symbol=_sym)),
                       row=2, col=1)  # fmt: skip
        _row = dict(method=_name, n=len(_cl))
        for _label, _lo, _hi in (("cruise, CL 0.15-0.40", 0.15, 0.40), ("slow, CL 0.40-0.65", 0.40, 0.65)):
            _m = (_cl >= _lo) & (_cl < _hi) & np.isfinite(_pred(_cl))
            _row[f"{_label}: median dCD"] = round(float(np.median(_cd[_m] - _pred(_cl[_m]))), 4) if _m.any() else None
            _row[f"{_label}: measured/predicted"] = round(float(_cd[_m].sum() / _pred(_cl[_m]).sum()), 2) if _m.any() else None
        _rows.append(_row)
    _fig.add_hline(y=0, line=dict(color=SWEEP, width=1), row=2, col=1)
    _fig.update_yaxes(title="CD", range=[0, 0.06], row=1, col=1)
    _fig.update_yaxes(title="CD less predicted", range=[-0.015, 0.02], row=2, col=1)
    _fig.update_xaxes(title="CL", range=[0.05, 0.8], row=2, col=1)
    style(_fig, f"September folded-prop glides, drag by method (airspeed scale {scale_of(FOLDED_GLIDE_LOGS[0]):.3f}; "
          "medians per 0.1 CL, bars the quartiles)", height=640)  # fmt: skip
    mo.vstack([_fig, mo.md("**Measured against the predicted polar**, by CL range:"), pd.DataFrame(_rows)])
    return


@app.cell
def _(mo):
    smooth_s = mo.ui.slider(1.0, 8.0, step=0.5, value=3.0, show_value=True,
                            label="Length of the fit for the climb rate and dV/dt (s)")  # fmt: skip
    mo.vstack([
        mo.md(r"""
    ### Every sample instead of windows

    The same folded-prop glides, a point at every 10 Hz sample instead of one per window. The drag
    still needs the energy rate, a derivative of height and airspeed, so each sample's
    climb rate and dV/dt are the slopes of a straight-line fit over a few seconds centred
    on it (the slider; shorter is noisier). The airspeed rule of the windows is dropped:
    the airspeed can change through a glide, as dV/dt is taken out sample by sample.

    The colour is the share of each airspeed (or CL) column's samples in each cell, so a
    column shows the spread of L/D at that airspeed whatever the time spent there; the
    white markers are the column medians. Columns with under 5 s of samples are blank.
    Neighbouring samples share most of their fit, so the spread is real but the samples
    are not independent: there is no more information here than in the windows, only less
    averaging.
    """),
        smooth_s,
    ])  # fmt: skip
    return (smooth_s,)


@app.cell
def _(FOLDED_GLIDE_LOGS, have_logs, mo, state_of):
    mo.stop(not have_logs)
    with mo.status.spinner("Reading the glide log"):
        glide_states = {n: state_of(n)[0] for n in FOLDED_GLIDE_LOGS}
    return (glide_states,)


@app.cell
def _(
    FLIGHT, SWEEP, V, binned_median, chord, est_scale, glide_points, glide_states, go, level, make_subplots, mass,
    np, pd, rescale_state, S, scale_of, smooth_s, steady_samples, style, sweep,
):
    _samples = pd.concat([steady_samples(rescale_state(st, scale_of(n) / est_scale[n]), "glide",
                                         smooth=smooth_s.value).assign(log=n)
                          for n, st in glide_states.items()], ignore_index=True)  # fmt: skip
    _gp = glide_points(_samples, mass, S, chord)
    _samples["cl"], _samples["cd"] = _gp.cl.to_numpy(), _gp.cd.to_numpy()
    _samples["ld"] = _samples.cl / _samples.cd
    _rate = 10.0  # Hz

    def _centres(e):
        return (e[1:] + e[:-1]) / 2

    def _heat(x, y, xe, ye):
        h, _, _ = np.histogram2d(x, y, [xe, ye])
        h = h.T
        n = h.sum(axis=0, keepdims=True)
        z = np.where(n >= 5 * _rate, h / np.where(n > 0, n, 1), np.nan)
        return go.Heatmap(x=_centres(xe), y=_centres(ye), z=z, coloraxis="coloraxis",
                          hovertemplate="%{x:.2f}, %{y:.3f}: %{z:.1%} of the column<extra></extra>")  # fmt: skip

    _fig = make_subplots(rows=1, cols=2, horizontal_spacing=0.1,
                         subplot_titles=("L/D against equivalent airspeed", "Drag polar: CD against CL"))  # fmt: skip
    _s = sweep[sweep.cd.notna()]
    _f = level["flight"]["likely"]
    _ve, _lde = np.arange(8.5, 24.6, 0.5), np.arange(0, 30.1, 0.75)
    _cle, _cde = np.arange(0.05, 0.91, 0.025), np.arange(0, 0.0801, 0.002)
    _views = ((1, _samples.eas, _samples.ld, _ve, _lde, _s.u, _s.cl / _s.cd, V, _f["cl"] / _f["cd"]),
              (2, _samples.cl, _samples.cd, _cle, _cde, _s.cl, _s.cd, _f["cl"], _f["cd"]))  # fmt: skip
    for _col, _x, _y, _xe, _ye, _px, _py, _fx, _fy in _views:
        _first = _col == 1
        _fig.add_trace(_heat(_x, _y, _xe, _ye), row=1, col=_col)
        _b = binned_median(_x, _y, _xe)
        _b = _b[_b.n >= 5 * _rate]
        _fig.add_trace(go.Scatter(x=_b.x, y=_b.y, mode="markers", name="Column median", showlegend=_first,
                                  marker=dict(size=7, color="white", line=dict(color="black", width=1))),
                       row=1, col=_col)  # fmt: skip
        _fig.add_trace(go.Scatter(x=_px, y=_py, mode="lines", name="Prediction", showlegend=_first,
                                  line=dict(color=SWEEP, width=2)), row=1, col=_col)  # fmt: skip
        _fig.add_trace(go.Scatter(x=_fx, y=_fy, mode="lines", name="Flight model", showlegend=_first,
                                  line=dict(color=FLIGHT, width=2, dash="dash")), row=1, col=_col)  # fmt: skip
    _fig.update_xaxes(title="EAS (m/s)", range=[8.5, 24.5], row=1, col=1)
    _fig.update_yaxes(title="L/D", range=[0, 30], row=1, col=1)
    _fig.update_xaxes(title="CL", range=[0.05, 0.9], row=1, col=2)
    _fig.update_yaxes(title="CD", range=[0, 0.08], row=1, col=2)
    _fig.update_layout(coloraxis=dict(colorscale="Blues", cmin=0, colorbar=dict(title="share", tickformat=".0%", len=0.8)))
    style(_fig, f"Every folded-prop glide sample ({len(_samples) / _rate / 60:.1f} min), energy rate from a "
          f"{smooth_s.value:g} s fit", height=540)  # fmt: skip
    return


@app.cell
def _(mo):
    mo.md(r"""
    ## 2. Battery power against airspeed

    Level flight at sea-level ISA. The flight data's powered windows are brought to the
    same conditions in two steps, both approximations:

    - **to level flight**: each window's measured power times the flight model's ratio
      of level-flight power to the power at the window's climb and acceleration
      (the flight model, so the correction does not lean on the prediction);
    - **to sea level**: power times $\sqrt{\rho/\rho_0}$ at the window's EAS, which is
      exact for the drag power at a fixed CL but ignores how the propeller's efficiency
      changes with density.

    The panel below it avoids both: measured power over each model's power at the
    window's own airspeed, density, climb and acceleration.
    """)
    return


@app.cell
def _(
    COLOURS, ENDS, ISA_RHO0, KENYA, NAMES, SWEEP, V, DATA, band, binned_median, data_trace, go, level, mass, models,
    np, powered_check, powered_fit, style, sweep,
):
    def to_level_sea(w):
        _f = models["flight"]
        _lvl = _f.operate(w.tas, w.rho, None, mass)["power"]
        _act = _f.operate(w.tas, w.rho, None, mass, w.load_factor, w.climb, w.dVdt)["power"]
        _fac = _lvl / _act
        _ok = (_fac > 0.6) & (_fac < 1.6)  # drop windows where the correction is most of the answer
        return w.eas[_ok], (w.power_prop * _fac * np.sqrt(w.rho / ISA_RHO0))[_ok]

    _fig = go.Figure()
    _s = sweep[sweep.power.notna()]
    band(_fig, _s.u, _s.power, _s.power_low, _s.power_high, SWEEP, "Prediction (AVL + build-up + prop/motor)")
    for _k in ("predicted", "flight", "hybrid"):
        _l = level[_k]
        band(_fig, V, _l["likely"]["power"], _l["low"]["power"], _l["high"]["power"], COLOURS[_k], NAMES[_k],
             dash="dash")  # fmt: skip
    _edges = np.arange(8.5, 25, 1.0)
    for _w, _name, _c, _sym in ((powered_fit, "Powered windows, UK logs (fit)", DATA, "circle"),
                                (powered_check, "Powered windows, kenya_1 (check)", KENYA, "diamond")):  # fmt: skip
        _x, _y = to_level_sea(_w)
        _fig.add_trace(go.Scatter(x=_x, y=_y, mode="markers", name=_name, legendgroup=_name, showlegend=False,
                                  marker=dict(size=4, color=_c, opacity=0.3, symbol=_sym)))  # fmt: skip
        _fig.add_trace(data_trace(binned_median(_x, _y, _edges), _name, _c, _sym))
    _fig.update_xaxes(title="EAS (m/s)", range=[8.5, 24.5])
    _fig.update_yaxes(title="Battery power, level flight, sea level (W)", range=[0, 300])
    style(_fig, "Battery power in level flight at sea level", height=520)
    return


@app.cell
def _(
    COLOURS, ENDS, KENYA, DATA, NAMES, binned_median, compare, data_trace, folded_glides, go, have_logs,
    make_subplots, mass, mo, models, np, pd, powered_check, powered_fit, style,
):
    mo.stop(not have_logs)
    _keys = ("predicted", "flight", "hybrid")
    _fig = make_subplots(rows=1, cols=3, shared_yaxes=True, horizontal_spacing=0.03,
                         subplot_titles=[NAMES[k] for k in _keys])  # fmt: skip
    _edges = np.arange(8.5, 25, 1.0)
    for _j, _k in enumerate(_keys, start=1):
        for _w, _name, _c, _sym in ((powered_fit, "UK logs (fit)", DATA, "circle"),
                                    (powered_check, "kenya_1 (check)", KENYA, "diamond")):  # fmt: skip
            _cmp = compare(models[_k], _w, mass)
            _fig.add_trace(go.Scatter(x=_w.eas, y=_cmp.ratio, mode="markers", showlegend=False,
                                      marker=dict(size=4, color=_c, opacity=0.3, symbol=_sym)), row=1, col=_j)  # fmt: skip
            _fig.add_trace(data_trace(binned_median(_w.eas, _cmp.ratio, _edges), _name, _c, _sym, showlegend=_j == 1),
                           row=1, col=_j)  # fmt: skip
        _band = compare(models[_k], pd.concat([powered_fit, powered_check]), mass)
        _lo = float((_band.low / _band.likely).median())
        _hi = float((_band.high / _band.likely).median())
        _fig.add_hrect(y0=_lo, y1=_hi, fillcolor=COLOURS[_k], opacity=0.12, line_width=0, row=1, col=_j)
        _fig.add_hline(y=1, line=dict(color=COLOURS[_k], width=2), row=1, col=_j)
        _fig.update_xaxes(title="EAS (m/s)", range=[8.5, 24.5], row=1, col=_j)
    _fig.update_yaxes(title="Measured / model power", range=[0, 2.5], row=1, col=1)
    style(_fig, "Measured battery power over each model's, at each window's own conditions (shaded: the model's "
          "median low-high band)", height=460)  # fmt: skip

    _rows = []
    for _k in _keys:
        _r = dict(model=NAMES[_k])
        for _label, _w in (("folded glides, CD", folded_glides), ("fit powered, power", powered_fit),
                           ("kenya_1 powered, power", powered_check)):  # fmt: skip
            _cmp = compare(models[_k], _w, mass)
            _r[_label] = round(float(_cmp.measured.sum() / _cmp.likely.sum()), 2)
        _rows.append(_r)
    mo.vstack([_fig, mo.md("**Measured over model likely**, summed over the windows:"), pd.DataFrame(_rows)])
    return


@app.cell
def _(CHECK_LOGS, FIT_LOGS, have_logs, mo):
    mo.stop(not have_logs)
    log_pick = mo.ui.dropdown(options=FIT_LOGS + CHECK_LOGS, value=CHECK_LOGS[0], label="Flight")
    mo.vstack([
        mo.md(r"""
    ## 3. Battery charge used on a flight: models against the integrated current

    Each model is run along the flight as it was flown (`mission.replay`): at every
    sample the logged true airspeed, density, bank, climb and acceleration give the
    model's battery power, and where the throttle is off the motor is off. The model's
    power is turned into current at the measured pack voltage and integrated, against
    the integrated current from the propulsion battery monitors (0 and 1, which read the
    load). The bottom panel takes the solar charging off both: the charge drawn from
    the packs, with the model's solar power at clear sky for the log's place and time.

    `kenya_1` is the fair test: no model was fitted to it.
    """),
        log_pick,
    ])  # fmt: skip
    return (log_pick,)


@app.cell
def _(
    ENDS, airborne, cumulative, est_scale, log_pick, log_utc, mo, models, np, pd, replay, replay_environment,
    rescale_state, scale_of, state_of,
):
    with mo.status.spinner(f"Replaying {log_pick.value} through the models"):
        _state, _log = state_of(log_pick.value)
        _state = rescale_state(_state, scale_of(log_pick.value) / est_scale[log_pick.value])
        _env = replay_environment(_state, log_utc(_log))
        flown = _state[airborne(_state)].reset_index(drop=True)
        reps = {k: replay(m, _state, _env) for k, m in models.items()}
    _t = flown.t.to_numpy()
    _volts = flown.voltage.interpolate(limit_direction="both").to_numpy()
    charge = pd.DataFrame(dict(minutes=(_t - _t[0]) / 60))
    charge["measured_load"] = cumulative(_t, flown.current) / 3.6  # mAh
    charge["measured_net"] = cumulative(_t, flown.current - flown.power_solar / _volts) / 3.6
    for _k, _rep in reps.items():
        for _e in ENDS:
            charge[f"{_k}_load_{_e}"] = cumulative(_t, _rep[f"load_{_e}"] / _volts) / 3.6
            charge[f"{_k}_net_{_e}"] = cumulative(_t, (_rep[f"load_{_e}"] - _rep[f"solar_{_e}"]) / _volts) / 3.6
    _dt = float(np.median(np.diff(_t)))
    smooth = max(int(round(30 / _dt)), 1)  # 30 s rolling mean for the power panel
    every = max(int(round(5 / _dt)), 1)  # plot every 5 s: the 10 Hz samples are too much for the page
    return charge, every, flown, reps, smooth


@app.cell
def _(
    COLOURS, DATA, ENDS, NAMES, SUN, band, charge, every, flown, go, log_pick, make_subplots, mo, pd, reps, smooth,
    style,
):
    _end = charge.iloc[-1]
    _x = charge.minutes.iloc[::every]
    _r = lambda s: pd.Series(s).rolling(smooth, center=True, min_periods=1).mean().iloc[::every]  # noqa: E731
    _c = charge.iloc[::every]
    _fig = make_subplots(rows=3, cols=1, shared_xaxes=True, vertical_spacing=0.06,
                         subplot_titles=("Power (30 s mean)", "Charge drawn by the load (propulsion and electronics)",
                                         "Charge drawn from the packs (load less solar)"))  # fmt: skip
    _fig.add_trace(go.Scatter(x=_x, y=_r(flown.power_prop), name="Measured load", line=dict(color=DATA, width=2)),
                   row=1, col=1)  # fmt: skip
    _fig.add_trace(go.Scatter(x=_x, y=_r(flown.power_solar), name="Measured solar", line=dict(color=SUN, width=2)),
                   row=1, col=1)  # fmt: skip
    _fig.add_trace(go.Scatter(x=_x, y=_r(reps["hybrid"]["solar_likely"] if "hybrid" in reps else
                                         reps["predicted"]["solar_likely"]),
                              name="Model solar, clear sky", line=dict(color=SUN, width=1.5, dash="dot")),
                   row=1, col=1)  # fmt: skip
    for _k, _rep in reps.items():
        _fig.add_trace(go.Scatter(x=_x, y=_r(_rep["load_likely"]), name=NAMES[_k], legendgroup=NAMES[_k],
                                  line=dict(color=COLOURS[_k], width=1.5, dash="dash")), row=1, col=1)  # fmt: skip
        for _row, _part in ((2, "load"), (3, "net")):
            band(_fig, _x, _c[f"{_k}_{_part}_likely"], _c[f"{_k}_{_part}_low"], _c[f"{_k}_{_part}_high"],
                 COLOURS[_k], NAMES[_k], _row, 1, dash="dash", legend=False)  # fmt: skip
    for _row, _part in ((2, "load"), (3, "net")):
        _fig.add_trace(go.Scatter(x=_x, y=_c[f"measured_{_part}"], name="Measured (integrated current)",
                                  showlegend=_row == 2, line=dict(color=DATA, width=3)), row=_row, col=1)  # fmt: skip
    _fig.update_yaxes(title="W", row=1, col=1)
    _fig.update_yaxes(title="mAh", row=2, col=1)
    _fig.update_yaxes(title="mAh", row=3, col=1)
    _fig.update_xaxes(title="Minutes airborne", row=3, col=1)
    style(_fig, f"{log_pick.value}: models against the integrated battery current", height=900)

    _rows = []
    for _k in reps:
        for _part, _label in (("load", "load"), ("net", "from the packs")):
            _rows.append(dict(model=NAMES[_k], charge=_label, measured_mAh=round(_end[f"measured_{_part}"]),
                              **{f"{e}_mAh": round(_end[f"{_k}_{_part}_{e}"]) for e in ENDS},
                              measured_less_likely_mAh=round(_end[f"measured_{_part}"] - _end[f"{_k}_{_part}_likely"]),
                              # a ratio means nothing for the packs' charge, which can end near zero
                              measured_over_likely=round(_end[f"measured_{_part}"] / _end[f"{_k}_{_part}_likely"], 2)
                              if _part == "load" else None))  # fmt: skip
    mo.vstack([_fig, mo.md(f"**At the end of the airborne part** ({_end.minutes:.0f} min):"), pd.DataFrame(_rows)])
    return


@app.cell
def _(mo, models):
    _opts = {"Hybrid model": "hybrid", "Predicted model": "predicted", "Flight model": "flight"}
    mission_model = mo.ui.dropdown(options={k: v for k, v in _opts.items() if v in models},
                                   value="Hybrid model" if "hybrid" in models else "Predicted model", label="Model")  # fmt: skip
    launch = mo.ui.slider(7.0, 15.0, step=0.5, value=10.0, label="Launch (local hour)", show_value=True)
    station = mo.ui.slider(0.5, 4.0, step=0.5, value=2.0, label="Hours on the pattern", show_value=True)
    mo.vstack([
        mo.md(r"""
    ## 4. A representative mission: 4000 m to 6000 m, with and without sun

    The February mission at the stand-in Chile site (−22.95, −67.80; ground at 4000 m),
    on 10 February, as in `examples/february/february_plan.py`: take off, climb in
    circles over home to 6000 m at 12 m/s EAS, fly 5 km east at 13 m/s, fly the scripted
    pattern (150 m circles at 12 m/s, 5900-6100 m), and fly home at 6000 m. The descent
    and landing are taken to cost nothing, so the mission ends overhead home at 6000 m.

    The air is the ISA 20 K warm (the analogue days for February are 19.7 K warm), with
    no wind. The sun is clear sky; "no sun" is the same mission at night, as it were.
    The battery is MACE0's assumed two 4S 5 Ah packs, 20% reserve.

    The top three panels are the mission's needs, flown with a battery too large to run
    out, so the curves run to the end in both cases. The bottom panel is the real pack's
    energy left: it starts full, so surplus solar power is spilled, and without sun it
    runs out.
    """),
        mo.hstack([mission_model, launch, station], justify="start", gap=2),
    ])  # fmt: skip
    return launch, mission_model, station


@app.cell
def _(
    Battery, ENDS, Goto, Loiter, MissionEnvironment, Pattern, SetSpeed, SimSettings, Simulator, Site, Takeoff,
    launch, mission_model, models, np, station,
):
    SITE = Site(-22.95, -67.80, 4000.0, "America/Santiago", "stand-in")
    _settings = SimSettings(dt=2.0, airspeed=12.0, max_bank=np.radians(35), climb_max=2.0, sink_min=1.0,
                            sink_max=3.0, loiter_radius=100.0, rtl_altitude=200.0, land_sink=1.0,
                            max_time=10 * 3600.0)  # fmt: skip
    _legs = [
        Takeoff(4300.0, 1),
        SetSpeed(12.0, 2),
        Loiter(0.0, 0.0, 6000.0, 100.0, to_alt=True, item=3),
        SetSpeed(13.0, 4),
        Goto(5000.0, 0.0, 6000.0, 5),
        Pattern(5000.0, 0.0, 12.0, 0.0, 5900.0, 6100.0, duration=station.value * 3600, item=6, radius_m=150.0,
                name="pattern"),
        SetSpeed(13.0, 7),
        Goto(0.0, 0.0, 6000.0, 8),
    ]
    _h, _m = int(launch.value), int(round(60 * (launch.value % 1)))
    _start = SITE.time(f"2027-02-10 {_h:02d}:{_m:02d}")
    pack = Battery(4, 10.0, 0.017, reserve=0.2, name="MACE0 2 x 4S 5 Ah (assumed)")
    _big = Battery(4, 1000.0, 0.017, reserve=0.0)
    _model = models[mission_model.value]
    needs, left = {}, {}
    for _sun in (True, False):
        _env = MissionEnvironment(SITE, _start, (station.value + 2) * 3600, temperature_offset=20.0, solar=_sun)
        needs[_sun] = {e: Simulator(_model, _big, _env, _settings).run(_legs, e, heading0=np.pi / 2) for e in ENDS}
        left[_sun] = Simulator(_model, pack, _env, _settings).run(_legs, "likely", heading0=np.pi / 2)
    return left, needs, pack


@app.cell
def _(
    ENDS, GREY, HYBRID, KENYA, PRED, SUN, band, go, left, make_subplots, mission_model, mo, needs, pack,
    pd, style,
):
    PHASES = {1: "take-off", 3: "climb", 5: "out", 6: "pattern", 8: "home"}
    _fig = make_subplots(rows=4, cols=1, shared_xaxes=True, vertical_spacing=0.05, row_heights=[0.14, 0.3, 0.3, 0.26],
                         subplot_titles=("Height", "Power", "Energy since launch",
                                         f"Energy left in the pack ({pack.name})"))  # fmt: skip
    _d = {s: {e: needs[s][e].data.iloc[::5] for e in ENDS} for s in needs}  # every 10 s
    _x = _d[True]["likely"].t / 3600
    _fig.add_trace(go.Scatter(x=_x, y=_d[True]["likely"].h, name="Height", showlegend=False,
                              line=dict(color=GREY, width=2)), row=1, col=1)  # fmt: skip
    for _ph, _g in _d[True]["likely"].groupby("item"):
        if _ph in PHASES and _ph != 1:
            _fig.add_vrect(x0=_g.t.min() / 3600, x1=_g.t.max() / 3600, fillcolor=GREY,
                           opacity=0.06 if _ph % 2 else 0.12, line_width=0)  # fmt: skip
            _fig.add_annotation(x=(_g.t.min() + _g.t.max()) / 7200, y=6150, text=PHASES[_ph], showarrow=False,
                                row=1, col=1, font=dict(size=11, color=GREY))  # fmt: skip

    def _e(s, col, e):
        return _d[s][e][col]

    def _p(col, e):  # power: 1-minute mean (it swings around each circle as the wing tilts to the sun)
        return needs[True][e].data[col].rolling(30, center=True, min_periods=1).mean().iloc[::5]

    # power
    band(_fig, _x, _p("power_load", "likely"), _p("power_load", "low"), _p("power_load", "high"), KENYA,
         "Load: propulsion + electronics (= from the pack without sun)", 2, 1)  # fmt: skip
    band(_fig, _x, _p("power_solar", "likely"), _p("power_solar", "low"), _p("power_solar", "high"), SUN,
         "Solar in (clear sky)", 2, 1)  # fmt: skip
    _fig.add_trace(go.Scatter(x=_x, y=_p("power_battery", "likely"), name="From the pack, with sun",
                              line=dict(color=HYBRID, width=2)), row=2, col=1)  # fmt: skip
    _fig.add_hline(y=0, line=dict(color=GREY, width=1), row=2, col=1)
    # energy
    _el = {e: _d[True][e].energy_load for e in ENDS}
    _es = {e: _d[True][e].energy_solar for e in ENDS}
    band(_fig, _x, _el["likely"], _el["low"], _el["high"], KENYA, "Load: propulsion + electronics (= from the pack without sun)", 3, 1,
         legend=False)
    band(_fig, _x, _es["likely"], _es["low"], _es["high"], SUN, "", 3, 1, legend=False)
    band(_fig, _x, _e(True, "energy_battery", "likely"), _e(True, "energy_battery", "low"),
         _e(True, "energy_battery", "high"), HYBRID, "From the pack, with sun", 3, 1, legend=False)  # fmt: skip
    _usable = float(pack.energy_between(pack.reserve, 1.0))
    _fig.add_hline(y=_usable, line=dict(color=PRED, dash="dash", width=1.5), row=3, col=1,
                   annotation_text=f"pack to reserve, {_usable:.0f} Wh", annotation_position="top left")  # fmt: skip
    # the real pack
    for _sun, _c, _name in ((True, HYBRID, "Pack, with sun"), (False, KENYA, "Pack, no sun")):
        _l = left[_sun].data.iloc[::5]
        _fig.add_trace(go.Scatter(x=_l.t / 3600, y=pack.energy_between(0, _l.soc), name=_name,
                                  line=dict(color=_c, width=2.5, dash=None if _sun else "dash")), row=4, col=1)  # fmt: skip
    _fig.add_hline(y=float(pack.energy_between(0, pack.reserve)), line=dict(color=PRED, dash="dash", width=1.5),
                   row=4, col=1, annotation_text="reserve", annotation_position="top left")  # fmt: skip
    _fig.update_yaxes(title="m AMSL", row=1, col=1)
    _fig.update_yaxes(title="W", row=2, col=1)
    _fig.update_yaxes(title="Wh", row=3, col=1)
    _fig.update_yaxes(title="Wh", rangemode="tozero", row=4, col=1)
    _fig.update_xaxes(title="Hours after launch", row=4, col=1)
    style(_fig, f"The mission with the {mission_model.selected_key.lower()} (bands: low-high ends; power as 1-minute means)",
          height=1050)

    _rows = []
    for _sun in (True, False):
        for _end in ENDS:
            _s = needs[_sun][_end].summary
            _rows.append(dict(sun="clear sky" if _sun else "none", end=_end, hours=round(_s["duration"] / 3600, 2),
                              load_Wh=round(_s["energy_load"]), solar_Wh=round(_s["energy_solar"]),
                              from_pack_Wh=round(_s["energy_battery"])))  # fmt: skip
    _real = []
    for _sun in (True, False):
        _r = left[_sun]
        _real.append(dict(sun="clear sky" if _sun else "none", outcome=_r.reason,
                          hours_flown=round(_r.summary["duration"] / 3600, 2),
                          lowest_left_Wh=round(float(pack.energy_between(0, _r.data.soc.min()))),
                          left_at_end_Wh=round(float(pack.energy_between(0, _r.data.soc.iloc[-1])))))  # fmt: skip
    mo.vstack([_fig, mo.md("**What the mission needs** (a pack too big to run out; solar spilled only once it is full):"),
               pd.DataFrame(_rows), mo.md(f"**With the real pack** ({pack.name}, {_usable:.0f} Wh to the reserve, "
                                         "likely end):"), pd.DataFrame(_real)])  # fmt: skip
    return


if __name__ == "__main__":
    app.run()
