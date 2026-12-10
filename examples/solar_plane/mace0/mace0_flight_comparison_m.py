import marimo

__generated_with = "0.24.2"
app = marimo.App(width="medium", app_title="MACE0: measured against predicted")


@app.cell
def _():
    import sys
    from dataclasses import replace

    import marimo as mo
    import numpy as np
    import pandas as pd
    import plotly.graph_objects as go
    from loguru import logger
    from plotly.subplots import make_subplots

    sys.path.insert(0, str(mo.notebook_dir()))
    import flight_measurements as fm
    from mace0 import aircraft, main_wing

    from acdesign.atmosphere import Atmosphere
    from acdesign.performance.drag import FlightCalibration

    logger.remove()
    logger.add(sys.stderr, level="ERROR")

    S = aircraft.S
    G = 9.81
    SEP, AUG, KIN, SINK, MODEL, CAL, GREY = "#1f6fb4", "#e07b39", "#3a9d5d", "#7b4fc9", "#222222", "#c0392b", "#8c8c8c"
    CL_EDGES = np.arange(0.10, 0.80, 0.05)
    V_EDGES = np.arange(9.0, 23.0, 1.0)

    def style(fig, title=None, x=None, y=None, height=420):
        fig.update_layout(
            template="simple_white", height=height, hovermode="closest",
            title=dict(text=title, x=0.01, font=dict(size=15)) if title else None,
            margin=dict(l=60, r=20, t=50 if title else 30, b=50),
            legend=dict(orientation="h", x=0, y=-0.2),
        )
        fig.update_xaxes(showgrid=True, gridcolor="#ececec", title=x)
        fig.update_yaxes(showgrid=True, gridcolor="#ececec", title=y)
        return fig

    def band(fig, x, likely, low, high, colour, name, row=None, col=None, dash=None, opacity=0.15):
        """A likely line with a shaded low-high band behind it."""
        rgb = tuple(int(colour[i : i + 2], 16) for i in (1, 3, 5))
        kw = dict(row=row, col=col) if row else {}
        fig.add_trace(go.Scatter(x=x, y=high, mode="lines", line=dict(width=0), showlegend=False,
                                 hoverinfo="skip", legendgroup=name), **kw)
        fig.add_trace(go.Scatter(x=x, y=low, mode="lines", line=dict(width=0), fill="tonexty",
                                 fillcolor=f"rgba({rgb[0]},{rgb[1]},{rgb[2]},{opacity})", name=f"{name}, low-high",
                                 hoverinfo="skip", legendgroup=name), **kw)
        fig.add_trace(go.Scatter(x=x, y=likely, mode="lines", name=name, legendgroup=name,
                                 line=dict(color=colour, width=2.5, dash=dash)), **kw)
        return fig

    def flight_trace(b, x, y, name, colour, dash=None, value=None, symbol="circle", errors=True):
        """Flight bin medians, with the inter-quartile range of the samples as error bars."""
        value = value or y
        err = dict(type="data", symmetric=False, array=b[f"{value}75"] - b[y],
                   arrayminus=b[y] - b[f"{value}25"], color=colour, thickness=1) if errors else None
        return go.Scatter(
            x=b[x], y=b[y], mode="lines+markers", name=name, line=dict(color=colour, dash=dash, width=1.5),
            marker=dict(size=8, symbol=symbol, line=dict(color="white", width=1)), error_y=err,
        )

    return (
        AUG,
        Atmosphere,
        CAL,
        CL_EDGES,
        FlightCalibration,
        G,
        GREY,
        KIN,
        MODEL,
        S,
        SEP,
        SINK,
        V_EDGES,
        aircraft,
        band,
        fm,
        flight_trace,
        go,
        main_wing,
        make_subplots,
        mo,
        np,
        pd,
        replace,
        style,
    )


@app.cell(hide_code=True)
def _(aircraft, mo):
    _p = aircraft.propulsion
    mo.md(rf"""
    # MACE0: measured against predicted

    This notebook puts the MACE0 flight measurements (`mace0_flight_measurement_m.py`) next to the
    prediction (`performance_pipeline_m.py`) and shows where they agree and where they don't.

    - **The prediction** is today's `mace0.py`: tripped SG6041 polar on the cell-covered wing, the
      itemised drag items, AVL induced drag, **no flight calibration**. Its low–high band is the
      root-sum-square range of the build-up.
    - **The flight calibration** is shown as a separate term, fitted here to the September glides, and
      never folded into the prediction. MACE0 and MACE2 carry none (decided 2026-12-08,
      `docs/plans/drag-build-up.md`).
    - **Propulsion is a placeholder**: {_p.n} × {_p.propeller.diameter / 0.0254:.0f}×{_p.propeller.pitch / 0.0254:.0f}
      `MomentumPropeller` (profile efficiency {_p.propeller.profile_efficiency[1]:.2f},
      {_p.propeller.profile_efficiency[0]:.2f}–{_p.propeller.profile_efficiency[2]:.2f}) and a `FactorMotor` of
      {_p.motor.factor:.2f} ({_p.motor.factor_range[0]:.2f}–{_p.motor.factor_range[2]:.2f}), because the props and
      motors MACE0 flies are not confirmed (`docs/tasks/propulsion-hardware.md`). Every power comparison
      inherits that.

    The flight samples are not in the repository (`docs/tasks/mace0-flight-data-public.md`); the
    notebook reads them from `MACE0_FLIGHT_DATA` or `flight_test_data/`, as the measurement notebook
    does. The prediction runs live from the fast linear model (one AVL run), checked against the
    committed full sweep.
    """)
    return


@app.cell
def _(fm, mo):
    mo.stop(
        bool(fm.missing_files()),
        mo.md(
            f"**The flight samples are not here** ({fm.data_dir()}): missing {', '.join(fm.missing_files())}. "
            "Set `MACE0_FLIGHT_DATA` to the folder that holds them."
        ).callout(kind="warn"),
    )
    data = fm.load()
    glides, powered, kenya, pitot = data["glides"], data["powered"], data["kenya"], data["pitot"]
    return glides, kenya, pitot, powered


@app.cell
def _(Atmosphere, aircraft, mo, np, pd):
    atm = Atmosphere.alt(0)
    linear = aircraft.linear_model(atm, u_ref=15.0, avl_workspace=mo.notebook_dir() / "avl_workspace" / "comparison_notebook")
    U_DENSE = np.arange(9.5, 24.01, 0.25)
    predicted = linear.design_points(atm, U_DENSE).dropna(subset=["cd"])
    _full = pd.read_csv(mo.notebook_dir() / "airspeed_sweep_sl.csv").dropna(subset=["cd"])
    _m = _full.merge(predicted, on="u", suffixes=("_full", "_fast"))
    prediction_check = float((100 * (_m.power_fast / _m.power_full - 1)).abs().max())
    return atm, linear, predicted, prediction_check


@app.cell
def _(np, predicted):
    _p = predicted.sort_values("cl")

    def pred_cd(cl, end="cd"):
        """The prediction's C_D (cd, cd_low or cd_high) at C_L; NaN outside the prediction."""
        return np.interp(cl, _p.cl, _p[end], left=np.nan, right=np.nan)

    return (pred_cd,)


@app.cell
def _(CL_EDGES, S, V_EDGES, fm, glides):
    cal0 = fm.Calibration()
    coeffs = {(fl, a): fm.glide_coefficients(glides[glides.flight == fl], S, a, cal0)
              for fl in ("Sep", "Aug") for a in ("vane", "kinematic")}
    polars = {k: fm.binned(v, "CL", CL_EDGES) for k, v in coeffs.items()}
    sink = {fl: fm.sink_coefficients(glides[glides.flight == fl], S, cal0) for fl in ("Sep", "Aug")}
    sink_polar = {fl: fm.binned(v, "V", V_EDGES, value="CD") for fl, v in sink.items()}
    sink_rate = {fl: fm.binned(v, "V", V_EDGES, value="sink") for fl, v in sink.items()}
    return cal0, polars, sink_polar, sink_rate


@app.cell(hide_code=True)
def _(mo, prediction_check):
    mo.md(rf"""
    ## 1. The drag polar, September glides (props folded)

    The September glides are the clean case: props folded, vane on a forward pole. The shaded band
    is the prediction's low–high range; the points are the flight bin medians with the inter-quartile
    scatter of the samples. The fast model used for the prediction is within {prediction_check:.2f}% of
    the committed full sweep in power at every speed.
    """)
    return


@app.cell
def _(
    KIN,
    MODEL,
    SEP,
    SINK,
    band,
    flight_trace,
    go,
    make_subplots,
    polars,
    pred_cd,
    predicted,
    sink_polar,
    style,
):
    _p = predicted.sort_values("cl")
    _f = make_subplots(rows=2, cols=1, shared_xaxes=True, row_heights=[0.68, 0.32], vertical_spacing=0.05)
    band(_f, _p.cl, _p.cd, _p.cd_low, _p.cd_high, MODEL, "Prediction (no calibration)", 1, 1)
    _f.add_trace(flight_trace(polars[("Sep", "vane")], "CL", "CD", "Sep, accelerometers + vane α", SEP), 1, 1)
    _f.add_trace(flight_trace(polars[("Sep", "kinematic")], "CL", "CD", "Sep, kinematic α", KIN, "dot"), 1, 1)
    _f.add_trace(flight_trace(sink_polar["Sep"], "CL", "CD", "Sep, from sink rate (no error bars: wide)", SINK, "dot",
                              symbol="diamond", errors=False), 1, 1)
    for _k, _c, _n in ((("Sep", "vane"), SEP, "vane"), (("Sep", "kinematic"), KIN, "kinematic")):
        _b = polars[_k]
        _f.add_trace(go.Scatter(x=_b.CL, y=_b.CD - pred_cd(_b.CL), mode="lines+markers", line=dict(color=_c),
                                name=f"flight − prediction, {_n}", showlegend=False), 2, 1)
    _s = sink_polar["Sep"]
    _f.add_trace(go.Scatter(x=_s.CL, y=_s.CD - pred_cd(_s.CL), mode="lines+markers", line=dict(color=SINK, dash="dot"),
                            showlegend=False), 2, 1)
    _f.add_trace(go.Scatter(x=_p.cl, y=_p.cd_high - _p.cd, mode="lines", line=dict(color=MODEL, width=0),
                            showlegend=False, hoverinfo="skip"), 2, 1)
    _f.add_trace(go.Scatter(x=_p.cl, y=_p.cd_low - _p.cd, mode="lines", line=dict(color=MODEL, width=0), fill="tonexty",
                            fillcolor="rgba(34,34,34,0.15)", showlegend=False, hoverinfo="skip"), 2, 1)
    _f.add_hrect(y0=-0.004, y1=0.004, fillcolor="#1f6fb4", opacity=0.06, line_width=0, row=2, col=1,
                 annotation_text="±0.004 measurement", annotation_position="top right")
    _f.add_hline(y=0, line=dict(color=MODEL, width=1), row=2, col=1)
    style(_f, None, None, None, height=620)
    _f.update_yaxes(title="C_D", range=[0.0, 0.065], row=1, col=1)
    _f.update_yaxes(title="ΔC_D, flight − prediction", range=[-0.015, 0.025], row=2, col=1)
    _f.update_xaxes(title="Lift coefficient C_L", range=[0.1, 0.72], row=2, col=1)
    _f
    return


@app.cell
def _(fm, mo, np, polars, pred_cd, predicted, sink_polar):
    def _gap(b, cls=fm.CRUISE_CL):
        p = b.sort_values("CL")
        return float(np.nanmean(np.interp(cls, p.CL, p.CD, left=np.nan, right=np.nan) - pred_cd(cls)))

    _cls_sink = np.arange(0.15, 0.251, 0.05)  # where the sink method is usable (above about 16 m/s)
    _pb = predicted.sort_values("cl")
    _band = np.interp(fm.CRUISE_CL, _pb.cl, _pb.cd_high - _pb.cd_low) / 2
    _p_ld = (_pb.cl / _pb.cd)
    _f_ld = polars[("Sep", "vane")].CL / polars[("Sep", "vane")].CD
    drag_gaps = {
        "Sep, vane α": _gap(polars[("Sep", "vane")]),
        "Sep, kinematic α": _gap(polars[("Sep", "kinematic")]),
        "Sep, sink rate (C_L 0.15–0.25)": _gap(sink_polar["Sep"], _cls_sink),
    }
    mo.md(
        "**Cruise, C_L 0.15–0.40** (about 13–20 m/s), mean flight − prediction:\n\n"
        "| Method | ΔC_D | ΔC_D / predicted C_D |\n|---|---|---|\n"
        + "\n".join(f"| {k} | {v:+.4f} | {100 * v / float(np.mean(pred_cd(fm.CRUISE_CL))):+.0f}% |" for k, v in drag_gaps.items())
        + f"\n\nThe prediction's own half-band there is ±{_band.mean():.4f}; the measurement's is about ±0.004.\n\n"
        "- **Where they agree.** Through the cruise the September data sits on or just above the prediction, "
        "inside both the prediction's band and the measurement uncertainty: the a-priori build-up, with no "
        "fitted term, predicts the clean airframe's drag.\n"
        f"- **Where they don't: slow flight.** Above C_L ≈ 0.45 (below about 11 m/s) the vane data rises "
        f"steeply and the prediction does not. Measured L/D peaks at {np.nanmax(_f_ld):.1f} near C_L "
        f"{polars[('Sep', 'vane')].CL.iloc[int(np.nanargmax(_f_ld))]:.2f}; the prediction's L/D reaches "
        f"{_p_ld.max():.1f} at C_L {_pb.cl.iloc[int(np.argmax(_p_ld))]:.2f}. Kinematic α and the sink rate are too noisy at "
        "these speeds to confirm or rule it out (§4)."
    )
    return (drag_gaps,)


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 2. The flight calibration, kept apart

    If the September glides were used to calibrate MACE0, the term would be a `FlightCalibration`: a
    $C_D$ added on top of the build-up, with a low–high range from what the flights support, and a
    source. Below it is fitted from the cruise gap, with the range spanning the methods and the
    calibration sensitivities (vane ±1°, the wind-triangle pitot scale). It is applied to a **copy**
    of the aircraft and plotted next to the prediction, never in place of it.

    It is **not applied** to MACE0 or MACE2: the tripped polars and drag items now cover what an
    earlier fitted 0.007 used to, and a term fitted to the gap would count drag twice
    (`docs/plans/drag-build-up.md`, decision of 2026-12-08). The fit here is near zero, which is the
    point.
    """)
    return


@app.cell
def _(CL_EDGES, FlightCalibration, S, drag_gaps, fm, glides, np, pitot, pred_cd, replace):
    _sep = glides[glides.flight == "Sep"]
    _scale = float(pitot.set_index("flight").loc["Sep", "scale"])

    def _gap_for(cal, alpha="vane"):
        b = fm.binned(fm.glide_coefficients(_sep, S, alpha, cal), "CL", CL_EDGES).sort_values("CL")
        return float(np.nanmean(np.interp(fm.CRUISE_CL, b.CL, b.CD, left=np.nan, right=np.nan) - pred_cd(fm.CRUISE_CL)))

    _c0 = fm.Calibration()
    calibration_cases = {
        **drag_gaps,
        "Sep, vane −1°": _gap_for(replace(_c0, dalpha=-1)),
        "Sep, vane +1°": _gap_for(replace(_c0, dalpha=+1)),
        f"Sep, pitot scale {_scale:.2f}": _gap_for(replace(_c0, pitot_scale=_scale)),
    }
    _likely = drag_gaps["Sep, vane α"]
    _vals = list(calibration_cases.values())
    fitted_calibration = FlightCalibration(
        cd=_likely, low=min(_vals), high=max(_vals),
        source=(
            "Fitted in mace0_flight_comparison_m.py to the September 2026 MACE0 glides (props folded): mean "
            "flight minus prediction at C_L 0.15-0.40, accelerometers and vane; range across kinematic alpha, "
            f"the sink-rate method, vane +-1 deg and pitot scale {_scale:.2f}. Not applied to MACE0 or MACE2."
        ),
    )
    return calibration_cases, fitted_calibration


@app.cell
def _(
    CAL,
    MODEL,
    SEP,
    aircraft,
    atm,
    band,
    calibration_cases,
    fitted_calibration,
    flight_trace,
    go,
    linear,
    make_subplots,
    mo,
    polars,
    predicted,
    replace,
    style,
):
    _cal_model = replace(linear, aircraft=replace(aircraft, flight_calibration=fitted_calibration))
    calibrated = _cal_model.design_points(atm, predicted.u.to_numpy()).dropna(subset=["cd"])
    _f = make_subplots(rows=1, cols=2, column_widths=[0.42, 0.58], horizontal_spacing=0.12,
                       subplot_titles=("Cruise gap by method and calibration", "Prediction and prediction + calibration"))
    _f.add_trace(go.Bar(x=list(calibration_cases.values()), y=list(calibration_cases), orientation="h",
                        marker_color=[SEP] * 3 + ["#9cc3f0"] * (len(calibration_cases) - 3), showlegend=False,
                        hovertemplate="%{y}: ΔC_D %{x:+.4f}<extra></extra>"), 1, 1)
    _f.add_vrect(x0=fitted_calibration.low, x1=fitted_calibration.high, fillcolor=CAL, opacity=0.1, line_width=0, row=1, col=1)
    _f.add_vline(x=fitted_calibration.cd, line=dict(color=CAL, width=2), row=1, col=1)
    _p, _c = predicted.sort_values("cl"), calibrated.sort_values("cl")
    band(_f, _p.cl, _p.cd, _p.cd_low, _p.cd_high, MODEL, "Prediction", 1, 2)
    band(_f, _c.cl, _c.cd, _c.cd_low, _c.cd_high, CAL, "Prediction + fitted calibration (not applied)", 1, 2, dash="dash", opacity=0.08)
    _f.add_trace(flight_trace(polars[("Sep", "vane")], "CL", "CD", "Sep, vane α", SEP), 1, 2)
    style(_f, None, None, None, height=440)
    _f.update_xaxes(title="ΔC_D (flight − prediction)", row=1, col=1)
    _f.update_yaxes(autorange="reversed", row=1, col=1)
    _f.update_xaxes(title="C_L", range=[0.1, 0.5], row=1, col=2)
    _f.update_yaxes(title="C_D", range=[0.0, 0.045], row=1, col=2)
    _row = calibrated.loc[(calibrated.u - 15).abs().idxmin()]
    _pr = predicted.loc[(predicted.u - 15).abs().idxmin()]
    mo.vstack([
        _f,
        mo.md(
            f"""
    **Fitted term:** `FlightCalibration(cd={fitted_calibration.cd:+.4f}, low={fitted_calibration.low:+.4f}, high={fitted_calibration.high:+.4f})`.
    At 15 m/s the prediction is C_D {_pr.cd:.4f} ({_pr.cd_low:.4f}–{_pr.cd_high:.4f}); with the term it would
    be {_row.cd:.4f} ({_row.cd_low:.4f}–{_row.cd_high:.4f}), with `calibration_cd` = {_row.calibration_cd:+.4f} in its
    own column. The range the flights allow, {fitted_calibration.low:+.4f} to {fitted_calibration.high:+.4f}, is set
    mostly by the vane offset and spans zero: the glides can't tell a calibration from no calibration.
            """
        ),
    ])
    return


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 3. August glides: freewheeling props, which the prediction leaves out

    In August the ESC brake was not set, so the folding props freewheeled. The prediction has no
    item for that: it is the configuration with the props stopped and folded. The August data sits
    above the prediction by a roughly constant $\Delta C_D$, which is how a parasitic item looks. A
    mission phase with the motors off and the props not folded would need a `DragItem` for it.
    """)
    return


@app.cell
def _(
    AUG,
    KIN,
    MODEL,
    S,
    SEP,
    aircraft,
    band,
    fm,
    flight_trace,
    go,
    mo,
    np,
    polars,
    pred_cd,
    predicted,
    style,
):
    _p = predicted.sort_values("cl")
    _f = go.Figure()
    band(_f, _p.cl, _p.cd, _p.cd_low, _p.cd_high, MODEL, "Prediction (props folded)")
    _f.add_trace(flight_trace(polars[("Aug", "vane")], "CL", "CD", "Aug, vane α", AUG))
    _f.add_trace(flight_trace(polars[("Aug", "kinematic")], "CL", "CD", "Aug, kinematic α", KIN, "dot"))
    _f.add_trace(flight_trace(polars[("Sep", "vane")], "CL", "CD", "Sep, vane α", SEP, "dot"))
    style(_f, "August glides against the prediction", "C_L", "C_D", height=420)
    _f.update_xaxes(range=[0.1, 0.65])
    _f.update_yaxes(range=[0.0, 0.06])

    def _cr(b):
        q = b.sort_values("CL")
        return np.interp(fm.CRUISE_CL, q.CL, q.CD, left=np.nan, right=np.nan)

    freewheel = {
        "Aug − prediction, vane": float(np.nanmean(_cr(polars[("Aug", "vane")]) - pred_cd(fm.CRUISE_CL))),
        "Aug − prediction, kinematic": float(np.nanmean(_cr(polars[("Aug", "kinematic")]) - pred_cd(fm.CRUISE_CL))),
        "Aug − Sep, vane": float(np.nanmean(_cr(polars[("Aug", "vane")]) - _cr(polars[("Sep", "vane")]))),
        "Aug − Sep, kinematic": float(np.nanmean(_cr(polars[("Aug", "kinematic")]) - _cr(polars[("Sep", "kinematic")]))),
    }
    _n = aircraft.propulsion.n
    mo.vstack([
        _f,
        mo.md(
            "| Comparison, C_L 0.15–0.40 | ΔC_D | Drag area per prop, ΔC_D·S / " + str(_n) + " |\n|---|---|---|\n"
            + "\n".join(f"| {k} | {v:+.4f} | {v * S / _n * 1e4:.0f} cm² |" for k, v in freewheel.items())
            + "\n\nThe methods disagree on the size (the August vane needed a 0.4 gain and its own offset, and kinematic α "
            "is noisy on both days), but every one puts August above September and above the prediction. At 15 m/s "
            f"(q ≈ {0.5 * 1.225 * 15**2:.0f} Pa), ΔC_D {freewheel['Aug − Sep, vane']:.4f} is about "
            f"{freewheel['Aug − Sep, vane'] * 0.5 * 1.225 * 15**2 * S:.1f} N, "
            f"{100 * freewheel['Aug − Sep, vane'] / float(pred_cd(aircraft.mass.m[0] * 9.81 / (0.5 * 1.225 * 15**2 * S))):.0f}% "
            "of the predicted cruise drag."
        ),
    ])
    return (freewheel,)


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 4. Sink rate and glide ratio against airspeed

    The same comparison in the terms a pilot sees: total-energy sink rate (from energy, no vane) and
    $L/D$ (accelerometers and vane) against airspeed, with the prediction's
    $w = V\,C_D/C_L$ for 1 g flight at 4.5 kg.
    """)
    return


@app.cell
def _(
    AUG,
    MODEL,
    SEP,
    band,
    flight_trace,
    make_subplots,
    polars,
    predicted,
    sink_rate,
    style,
):
    _p = predicted.sort_values("u")
    _f = make_subplots(rows=1, cols=2, horizontal_spacing=0.1,
                       subplot_titles=("Sink rate (energy method)", "L/D (accelerometers + vane)"))
    band(_f, _p.u, _p.u * _p.cd / _p.cl, _p.u * _p.cd_low / _p.cl, _p.u * _p.cd_high / _p.cl, MODEL, "Prediction", 1, 1)
    _f.add_trace(flight_trace(sink_rate["Sep"], "V", "sink", "Sep glides", SEP), 1, 1)
    _f.add_trace(flight_trace(sink_rate["Aug"], "V", "sink", "Aug glides (freewheeling)", AUG), 1, 1)
    band(_f, _p.u, _p.cl / _p.cd, _p.cl / _p.cd_high, _p.cl / _p.cd_low, MODEL, "Prediction L/D", 1, 2)
    for _fl, _c in (("Sep", SEP), ("Aug", AUG)):
        _b = polars[(_fl, "vane")].assign(LD=lambda d: d.CL / d.CD)
        _f.add_trace(flight_trace(_b.assign(LD25=_b.CL / _b.CD75, LD75=_b.CL / _b.CD25), "V", "LD",
                                  f"{_fl}, vane", _c, "dot"), 1, 2)
    style(_f, None, None, None, height=440)
    _f.update_xaxes(title="Airspeed (m/s)", range=[9, 22])
    _f.update_yaxes(title="Sink rate (m/s)", range=[0, 4], row=1, col=1)
    _f.update_yaxes(title="L/D", range=[0, 22], row=1, col=2)
    _f
    return


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    From about 17 to 20 m/s the September sink rate matches the prediction closely, and the August
    glides sit above it, as their extra drag says they should. Below about 16 m/s the September sink is
    *lower* than predicted while the vane $L/D$ is lower too: slow glides on a windy day with thermals
    spent a lot of time in rising air, so the energy method can't settle the low-speed question either
    way. The fastest September bins have few samples. The vane puts the best $L/D$ near 11 m/s, at
    about 14, where the prediction keeps improving to the edge of its polar data.

    ## 5. Lift slope and angle of attack
    """)
    return


@app.cell
def _(KIN, MODEL, SEP, go, mo, np, polars, predicted, style):
    _f = go.Figure()
    _p = predicted.sort_values("cl")
    _f.add_trace(go.Scatter(x=_p.cl, y=_p.alpha, mode="lines", name="Prediction (fast model)", line=dict(color=MODEL, width=2.5)))
    _txt = []
    for _m, _c in (("vane", SEP), ("kinematic", KIN)):
        _b = polars[("Sep", _m)]
        _f.add_trace(go.Scatter(x=_b.CL, y=_b.alpha, mode="lines+markers", name=f"Sep, {_m} α", line=dict(color=_c)))
        _k = _b[_b.CL.between(0.12, 0.45)]
        _txt.append(f"{_m} {np.polyfit(_k.alpha, _k.CL, 1)[0]:.3f}")
    _k = _p[_p.cl.between(0.12, 0.45)]
    _slope_p = np.polyfit(_k.alpha, _k.cl, 1)[0]
    style(_f, "α against C_L, September", "C_L", "α (deg)", height=380)
    _f.update_xaxes(range=[0.1, 0.7])
    mo.vstack([_f, mo.md(
        f"Trimmed lift slope at C_L 0.12–0.45, per degree: prediction {_slope_p:.3f}; flight " + ", ".join(_txt) + ". "
        "The vane's **offset** was partly set from an older AVL curve, so the level of the vane line is not an "
        "independent check; its slope is. The fast model sets its lift slopes at one reference speed (15 m/s), "
        "so its α at low speed is off by up to a degree or so."
    )])
    return


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 6. Power in level flight

    The steady level windows of the August powered circuits ($|\dot h|$ < 0.3 m/s) against the
    predicted electrical power at sea level, with its band (drag and placeholder propulsion
    combined). The prediction is for steady 1 g flight; the windows are only near it, and the
    measured power includes whatever $\dot E$ each window had.
    """)
    return


@app.cell
def _(
    MODEL,
    S,
    SEP,
    band,
    cal0,
    fm,
    go,
    mo,
    np,
    powered,
    predicted,
    style,
):
    windows = fm.power_windows(powered, S, cal0)
    level = windows[windows.vz.abs() < 0.3].copy()
    _p = predicted.sort_values("u")
    level["P_pred"] = np.interp(level.V, _p.u, _p.power)
    level["P_pred_low"] = np.interp(level.V, _p.u, _p.power_low)
    level["P_pred_high"] = np.interp(level.V, _p.u, _p.power_high)
    _f = go.Figure()
    band(_f, _p.u, _p.power, _p.power_low, _p.power_high, MODEL, "Prediction, placeholder propulsion")
    _f.add_trace(go.Scatter(x=windows.V, y=windows.P, mode="markers", name="all steady windows",
                            marker=dict(color="#bbbbbb", size=6)))
    _f.add_trace(go.Scatter(x=level.V, y=level.P, mode="markers", name="level windows",
                            marker=dict(color=SEP, size=9, line=dict(color="white", width=1))))
    style(_f, "Electrical power, August powered circuits", "Airspeed (m/s)", "Power (W)", height=420)
    _f.update_xaxes(range=[9, 23])
    _f.update_yaxes(range=[0, 400])
    _ratio = level.P.sum() / level.P_pred.sum()
    mo.vstack([_f, mo.md(
        f"Over the {len(level)} level windows, measured power is **{_ratio:.2f}×** the predicted likely power "
        f"(Σ measured / Σ predicted); against the high end of the band it is {level.P.sum() / level.P_pred_high.sum():.2f}×. "
        f"{int((level.P > level.P_pred_high).sum())} of {len(level)} windows are above the band. The drag is predicted "
        "well (§1), so the gap is in the propulsion: next section."
    )])
    return (windows,)


@app.cell(hide_code=True)
def _(aircraft, mo):
    _p = aircraft.propulsion
    mo.md(rf"""
    ## 7. The MACE0 efficiency gap

    In each powered window $\eta P = D V + \dot E$, and only $D/\eta$ is measured (measurement
    notebook, §7). Taking $D$ from the **prediction** at each sample's $C_L$ gives the overall
    efficiency the flights imply. The **model's** efficiency at the same thrust,
    $T = (DV + \dot E)/V$, comes from the placeholder propulsion: prop
    {_p.propeller.profile_efficiency[1]:.2f} profile efficiency (about 0.76 overall at these loads) times
    motor {_p.motor.factor:.2f}.

    The ratio of the two is the **installed factor**: the multiplier on the model's power that would make
    it match the flights, $\sum P_\text{{model}} / \sum P_\text{{measured}}$. It is shown, like the drag
    calibration, as a separate number; it is not applied (`docs/plans/propulsion-model.md`, decision of
    2026-12-07: leave the figures as the model gives them, with a warning, until the hardware is known).
    """)
    return


@app.cell
def _(S, aircraft, atm, cal0, fm, np, pd, polars, powered, pred_cd, windows):
    _w = windows.copy()
    for _end, _col in (("cd", "DV"), ("cd_low", "DV_low"), ("cd_high", "DV_high")):
        _w[_col] = fm.window_drag_power(powered, _w, lambda c, e=_end: pred_cd(np.clip(c, 0.1, 0.55), e), S, cal0)
    _gp = polars[("Sep", "vane")].sort_values("CL")
    _w["DV_glide"] = fm.window_drag_power(powered, _w, lambda c: np.interp(c, _gp.CL, _gp.CD), S, cal0)
    _w["T"] = (_w.DV + _w.Edot) / _w.V
    _w = _w[_w["T"] > 0].reset_index(drop=True)
    for _end in ("likely", "low", "high"):
        _op = aircraft.propulsion.operate(atm, _w.V.to_numpy(), _w["T"].to_numpy(), _end)
        _w[f"P_model_{_end}"] = _op.power.to_numpy()
    _w["eta_flown"] = (_w.DV + _w.Edot) / _w.P
    _w["eta_model"] = _w["T"] * _w.V / _w.P_model_likely
    gap_windows = _w
    _tot = lambda num, den: float(num.sum() / den.sum())
    gap = pd.Series({
        "eta_flown": _tot(_w.DV + _w.Edot, _w.P),
        "eta_flown_drag_low": _tot(_w.DV_low + _w.Edot, _w.P),
        "eta_flown_drag_high": _tot(_w.DV_high + _w.Edot, _w.P),
        "eta_flown_glide_drag": _tot(_w.DV_glide + _w.Edot, _w.P),
        "eta_model": _tot(_w["T"] * _w.V, _w.P_model_likely),
        "eta_model_low_end": _tot(_w["T"] * _w.V, _w.P_model_high),
        "installed_factor": _tot(_w.P_model_likely, _w.P),
        "measured_over_model": _tot(_w.P, _w.P_model_likely),
        "measured_over_model_high": _tot(_w.P, _w.P_model_high),
    })
    return gap, gap_windows


@app.cell
def _(CAL, MODEL, SEP, gap, gap_windows, go, mo, pd, style):
    _w = gap_windows
    _f = go.Figure()
    _f.add_trace(go.Scatter(x=_w.V, y=_w.eta_flown, mode="markers", name="flown, predicted drag",
                            marker=dict(color=SEP, size=8, line=dict(color="white", width=1)),
                            customdata=_w[["T", "P"]],
                            hovertemplate="V %{x:.1f} m/s, η %{y:.2f}<br>T %{customdata[0]:.1f} N, P %{customdata[1]:.0f} W<extra></extra>"))
    _f.add_trace(go.Scatter(x=_w.V, y=_w.eta_model, mode="markers", name="model at the same thrust (placeholder)",
                            marker=dict(color=MODEL, size=7, symbol="x")))
    _f.add_hline(y=gap.eta_flown, line=dict(color=SEP, dash="dot"),
                 annotation_text=f"flown, all windows {gap.eta_flown:.2f}", annotation_position="bottom right")
    _f.add_hline(y=gap.eta_model, line=dict(color=MODEL, dash="dot"),
                 annotation_text=f"model {gap.eta_model:.2f}", annotation_position="top right")
    _f.add_hline(y=gap.eta_model_low_end, line=dict(color=CAL, dash="dash", width=1),
                 annotation_text=f"model, low-efficiency end {gap.eta_model_low_end:.2f}", annotation_position="bottom left")
    style(_f, "Overall efficiency, electrical power to thrust power", "Airspeed (m/s)", "η", height=440)
    _f.update_yaxes(range=[0, 1.2])
    _byv = _w.groupby(pd.cut(_w.V, [9, 13, 15, 17, 19, 21, 24]), observed=True).agg(
        windows=("V", "size"), V=("V", "mean"), thrust_N=("T", "mean"), P_measured=("P", "mean"),
        P_model=("P_model_likely", "mean"), eta_flown=("eta_flown", "median"), eta_model=("eta_model", "median"))
    mo.vstack([
        _f,
        mo.md(
            f"""
    | | Overall η | Measured / model power |
    |---|---|---|
    | Flown, predicted drag (likely) | **{gap.eta_flown:.2f}** | |
    | Flown, predicted drag at its low / high end | {gap.eta_flown_drag_low:.2f} / {gap.eta_flown_drag_high:.2f} | |
    | Flown, measured glide drag instead (no model) | {gap.eta_flown_glide_drag:.2f} | |
    | Model at the same thrust, likely | **{gap.eta_model:.2f}** | {gap.measured_over_model:.2f} |
    | Model, high-power (low-efficiency) end | {gap.eta_model_low_end:.2f} | {gap.measured_over_model_high:.2f} |

    **Installed factor** (Σ model power / Σ measured power): **{gap.installed_factor:.2f}**. The flights need
    about {100 * (gap.measured_over_model - 1):.0f}% more electrical power than the placeholder propulsion
    gives for the same thrust, which is above even the band's high-power end. The drag is not the cause:
    with the predicted drag at either end of its range, or with the drag measured in the glides, the flown
    efficiency barely moves.

    By airspeed (medians per window):
            """
        ),
        mo.ui.table(_byv.reset_index(drop=True).round(2), selection=None, show_column_summaries=False),
        mo.md(
            f"The lowest-speed windows ({_byv.V.iloc[0]:.0f} m/s, {int(_byv.windows.iloc[0])} windows) need only about "
            f"{_byv.thrust_N.iloc[0] / 2:.1f} N per motor, and there the flown η is {_byv.eta_flown.iloc[0]:.2f}, the worst "
            f"of any speed; above 17 m/s it is {_w[_w.V > 17].eta_flown.median():.2f} against the model's "
            f"{_w[_w.V > 17].eta_model.median():.2f}. The model's η hardly changes with load, while a real motor and ESC "
            "lose a fixed no-load power ($I_0$, the ESC's own draw) that is a large share of a small output: "
            "**part-load losses** would give this shape, and a fixed motor factor of 0.85 can't show it. The `DCMotor` "
            "model can, once MACE0's motors are known (Kv, Rm, I0); the pipeline notebook shows the shape with an "
            "illustrative motor. There are few slow windows and the per-window scatter is large, so this points to "
            "a cause rather than proving it. Other possible causes: slipstream drag on the pod and wing, and props "
            "below APC's computed figures."
        ),
    ])
    return


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 8. Kenya: power at altitude, and solar input

    MACE0 V1 in Kenya, at about 1865 m and 30 °C. At a given equivalent airspeed the drag is the
    sea-level drag, and the power for the same thrust and propulsive efficiency is higher by
    $1/\sqrt\sigma$ (the true airspeed is). The prediction below is the sea-level power scaled that
    way, at 4.5 kg; V1's mass is not known, so this is rough.
    """)
    return


@app.cell
def _(
    AUG,
    MODEL,
    SEP,
    band,
    fm,
    go,
    kenya,
    main_wing,
    make_subplots,
    mo,
    np,
    pd,
    powered,
    predicted,
    style,
):
    _sigma = float(np.nanmedian(fm.kenya_density(kenya) / 1.225))
    _k = kenya[kenya.V.between(8, 18)]
    _kb = _k.groupby(pd.cut(_k.V, np.arange(8, 18.1, 1)), observed=True).agg(
        V=("V", "median"), P=("P_motor", "median"), P25=("P_motor", lambda x: x.quantile(0.25)),
        P75=("P_motor", lambda x: x.quantile(0.75)), n=("V", "size")).query("n > 30").reset_index(drop=True)
    _p = predicted[predicted.u <= 18].sort_values("u")
    _s = 1 / np.sqrt(_sigma)
    _f = make_subplots(rows=1, cols=2, column_widths=[0.6, 0.4], horizontal_spacing=0.12,
                       subplot_titles=(f"Kenya motor power (σ = {_sigma:.2f})", "Solar power"))
    band(_f, _p.u, _p.power * _s, _p.power_low * _s, _p.power_high * _s, MODEL, "Prediction scaled to altitude", 1, 1)
    _f.add_trace(go.Scatter(x=_kb.V, y=_kb.P, mode="lines+markers", name="Kenya, median and IQR", line=dict(color=SEP),
                            error_y=dict(type="data", symmetric=False, array=_kb.P75 - _kb.P, arrayminus=_kb.P - _kb.P25)), 1, 1)
    _solar = {f"Model: {main_wing.npanels} × {main_wing.cell_power} W": main_wing.solar_power, "UK August, in flight": float(powered.P_solar.median()),
              "Kenya, in flight": float(kenya.P_solar.median())}
    _f.add_trace(go.Bar(x=list(_solar), y=list(_solar.values()), marker_color=[MODEL, AUG, SEP], showlegend=False,
                        text=[f"{v:.0f} W" for v in _solar.values()], textposition="outside"), 1, 2)
    style(_f, None, None, None, height=420)
    _f.update_xaxes(title="EAS (m/s)", row=1, col=1)
    _f.update_yaxes(title="Motor power (W)", range=[0, 260], row=1, col=1)
    _f.update_yaxes(title="Solar power (W)", range=[0, 180], row=1, col=2)
    _pk = np.interp(_kb.V, _p.u, _p.power * _s)
    kenya_ratio = float(_kb.P.sum() / np.nansum(_pk))
    solar = _solar
    mo.vstack([_f, mo.md(
        f"Kenya power is about **{kenya_ratio:.2f}×** the scaled prediction over {_kb.V.min():.0f}–{_kb.V.max():.0f} m/s "
        "EAS: the same order as the UK gap, with an unknown mass and a whole hour of climbs and turns in it. "
        f"The model's {main_wing.solar_power:.0f} W ({main_wing.npanels} cells × {main_wing.cell_power} W) is close to "
        f"the in-flight solar in Kenya and about {main_wing.solar_power / _solar['UK August, in flight']:.1f}× the UK August "
        f"figure ({_solar['UK August, in flight'] / main_wing.npanels:.1f} W per cell): the 2.5 W per cell is a site and "
        "season figure, not a constant."
    )])
    return kenya_ratio, solar


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 9. Where they agree and where they don't
    """)
    return


@app.cell
def _(drag_gaps, fitted_calibration, freewheel, gap, kenya_ratio, mo, pd, solar):
    _model_solar = next(v for k, v in solar.items() if k.startswith("Model"))
    _rows = [
        ("Cruise drag, props folded (Sep glides, C_L 0.15–0.40)", "agree",
         f"flight − prediction {drag_gaps['Sep, vane α']:+.4f} (vane), {drag_gaps['Sep, kinematic α']:+.4f} (kinematic); "
         "inside the prediction's band and the ±0.004 measurement"),
        ("Flight calibration", "not needed",
         f"fitted {fitted_calibration.cd:+.4f} ({fitted_calibration.low:+.4f} to {fitted_calibration.high:+.4f}): spans zero; not applied"),
        ("Slow flight, C_L above about 0.45", "disagree (unconfirmed)",
         "vane drag rises steeply and L/D peaks near 11 m/s; the prediction keeps improving. Kinematic and energy methods too noisy to confirm"),
        ("Freewheeling props (Aug glides)", "not modelled",
         f"+{min(freewheel.values()):.4f} to +{max(freewheel.values()):.4f} in C_D by method; needs a DragItem for any "
         "motors-off phase with the props unfolded"),
        ("Lift slope", "agree", "flight vane and kinematic slopes close to the prediction; the vane offset is not an independent check"),
        ("Power for the same thrust (all steady windows)", "disagree",
         f"measured {gap.measured_over_model:.2f}× the model at the same thrust, above its high end ({gap.measured_over_model_high:.2f}×)"),
        ("Overall efficiency", "disagree",
         f"flown {gap.eta_flown:.2f} ({gap.eta_flown_drag_low:.2f}–{gap.eta_flown_drag_high:.2f} over the drag range), model {gap.eta_model:.2f}; "
         f"installed factor {gap.installed_factor:.2f}; worst at low thrust. Placeholder propulsion"),
        ("Power at altitude (Kenya, V1)", "disagree, rough", f"{kenya_ratio:.2f}× the scaled prediction; mass unknown"),
        ("Solar input", "agree in Kenya, high for the UK",
         f"model {_model_solar:.0f} W; in flight {solar['Kenya, in flight']:.0f} W in Kenya, {solar['UK August, in flight']:.0f} W in the UK in August"),
    ]
    mo.vstack([
        mo.ui.table(pd.DataFrame(_rows, columns=["what", "verdict", "numbers"]), selection=None,
                    show_column_summaries=False, wrapped_columns=["numbers"], page_size=12),
        mo.md(
            "**In short:** the a-priori drag build-up predicts MACE0's clean cruise drag with no fitted term, and the "
            "drag is not why the power is off. The power gap is in the propulsion, which is still a placeholder; the "
            "next step is the real motors and props (`docs/tasks/propulsion-hardware.md`), then the DC motor model "
            "against these windows. The slow-flight drag rise needs a calm-day, slow-speed glide test with an "
            "independently calibrated vane to settle."
        ),
    ])
    return


if __name__ == "__main__":
    app.run()
