import marimo

__generated_with = "0.24.2"
app = marimo.App(width="medium", app_title="Measuring MACE0 performance from flight data")


@app.cell
def _():
    import sys

    import marimo as mo
    import numpy as np
    import pandas as pd
    import plotly.graph_objects as go
    from loguru import logger
    from plotly.subplots import make_subplots

    sys.path.insert(0, str(mo.notebook_dir()))
    import flight_measurements as fm
    from mace0 import aircraft

    logger.remove()
    logger.add(sys.stderr, level="ERROR")

    S = aircraft.S  # the reference wing area the predictions use
    SEP, AUG, KIN, SINK, INK, GREY = "#1f6fb4", "#e07b39", "#3a9d5d", "#7b4fc9", "#222222", "#8c8c8c"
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

    def iqr_trace(b, x, y, name, colour, dash=None, value=None):
        value = value or y
        return go.Scatter(
            x=b[x], y=b[y], mode="lines+markers", name=name, line=dict(color=colour, dash=dash),
            marker=dict(size=7),
            error_y=dict(type="data", symmetric=False, array=b[f"{value}75"] - b[y],
                         arrayminus=b[y] - b[f"{value}25"], color=colour, thickness=1),
        )

    return (
        AUG,
        CL_EDGES,
        GREY,
        INK,
        KIN,
        S,
        SEP,
        SINK,
        V_EDGES,
        fm,
        go,
        iqr_trace,
        make_subplots,
        mo,
        np,
        pd,
        style,
    )


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    # Measuring MACE0 performance from flight data

    This notebook turns the MACE0 flight logs into **measured** performance, without using the
    performance model: drag polars, sink rate and glide ratio, lift slope, electrical power against
    airspeed and the overall propulsive efficiency. It says how each is measured, what it assumes and
    how uncertain it is. The next notebook (`mace0_flight_comparison_m.py`) puts these numbers next
    to the prediction.

    | Quantity | Flights | Method | Needs |
    |---|---|---|---|
    | Drag polar $C_D(C_L)$ | glides | accelerometers rotated by α | α (vane or kinematic), airspeed, mass |
    | Sink rate and $C_D$ from energy | glides | rate of loss of energy height | airspeed, climb rate, mass; still air |
    | Glide ratio per glide | glides | distance flown ÷ energy height lost | airspeed, height; still air |
    | Lift slope | glides | α against $C_L$ | α, airspeed, mass |
    | Power against airspeed | powered circuits | electrical power in steady 8 s windows | ESC current and voltage |
    | Overall efficiency η | powered circuits | $(D V + \dot E)/P$ | a drag polar (here, the glides') |
    | Power at altitude, solar input | Kenya flight | medians by airspeed | |

    /// admonition | The flight data is not in this repository
        type: info

    The samples are work data and stay out of the public repo
    (`docs/tasks/mace0-flight-data-public.md`). The notebook reads them from the folder named by the
    `MACE0_FLIGHT_DATA` environment variable, or `flight_test_data/` next to it, where they exist
    only in a local checkout. The processing is in `flight_measurements.py`.
    ///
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


@app.cell(hide_code=True)
def _(fm, glides, mo, powered):
    _n = glides.groupby("flight").agg(samples=("t", "size"), runs=("seg", "nunique"))
    mo.md(rf"""
    ## 1. What was flown, and how the samples were made

    | Data | Configuration | Samples (5 Hz) |
    |---|---|---|
    | **September glides** | Motor-off glides. **Props folded** (ESC brake set). **Vane on a forward pole**, gain 1. A windy day (see the wind-triangle fit in §6). | {_n.loc['Sep', 'samples']} in {_n.loc['Sep', 'runs']} glides |
    | **August glides** | Motor-off glides with the ESC brake **not** set, so the folding props probably **freewheeled**. Vane near the wing (gain 0.4). | {_n.loc['Aug', 'samples']} in {_n.loc['Aug', 'runs']} glides |
    | **August powered circuits** | Level flight, climbs and turns under power; no vane logged | {len(powered)} |
    | **Kenya flight** (MACE0 V1) | An hour at about 1865 m and 30 °C; mass not known | see §8 |

    The samples were cut from the ArduPilot logs by the flight test review's scripts (local, like the
    data):

    - **a glide** is any stretch with the throttle at its minimum (1000 µs). Its first 2 s (prop
      spin-down), manoeuvres ($|q| > 0.3$ or $|p| > 0.5$ rad/s), the crash and anything below 10 m
      are removed, and the 25 Hz log is thinned to 5 Hz;
    - `ax`, `az` are the **specific force** in body axes with the EKF accelerometer bias removed
      (gravity is not in them: in level flight $f_z \approx -g$);
    - `V` is the pitot airspeed, `z` and `vz` the EKF height and climb rate (up positive);
    - `alpha_vane` is the vane with that flight's calibration; `alpha_kin` is the **kinematic** angle
      of attack from EKF velocity minus EKF wind, which needs no vane but assumes no vertical air motion.

    **Assumptions used throughout:** mass {fm.MASS} kg (as weighed, "about right"); air density
    {fm.RHO} kg/m³ (the UK site is about 50 m above sea level; no temperature correction); the
    reference area is the model's wing area. The controls below change mass, pitot scale and vane
    offset, and every number after them is recomputed.
    """)
    return


@app.cell
def _(AUG, SEP, glides, go, style):
    _f = go.Figure()
    for _fl, _c in [("Sep", SEP), ("Aug", AUG)]:
        _f.add_histogram(x=glides[glides.flight == _fl].V, name=f"{_fl} glides", marker_color=_c,
                         opacity=0.7, xbins=dict(start=8, end=24, size=0.5))
    _f.update_layout(barmode="overlay")
    style(_f, "Where the glide data sits in airspeed", "Airspeed (m/s)", "Samples (5 Hz)", height=320)
    return


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 2. Calibration

    Three numbers turn the logs into coefficients, and none was measured independently of the
    aircraft:

    - **Mass.** $C_L$ and $C_D$ both scale with it.
    - **Pitot scale** (true ÷ indicated airspeed). `ARSPD_RATIO` was the same on both days, but a
      wind-triangle fit of GPS ground speed against pitot airspeed (table in §6) suggests the pitot read
      4–10% low. $q$ goes with $V^2$, so a 10% scale moves $C_L$ and $C_D$ by 21%.
    - **Vane offset.** Set by hand and partly by comparison with an older AVL $C_L$–α curve. Drag is
      the small difference between two large force components, so it is very sensitive to it (§3).

    Mass and pitot scale move points along a line through the origin of the polar: $C_L$ and $C_D$
    change together and $L/D$ does not. The vane offset changes $L/D$.
    """)
    return


@app.cell
def _(fm, mo):
    cal_ui = mo.ui.dictionary({
        "mass": mo.ui.slider(4.2, 4.8, step=0.05, value=fm.MASS, label="Mass (kg)", show_value=True),
        "pitot_scale": mo.ui.slider(0.95, 1.15, step=0.01, value=1.0, label="Pitot scale (true / indicated)",
                                    show_value=True),
        "dalpha": mo.ui.slider(-2.0, 2.0, step=0.1, value=0.0, label="Vane offset change (deg)", show_value=True),
    })
    cal_ui
    return (cal_ui,)


@app.cell
def _(cal_ui, fm):
    cal = fm.Calibration(**cal_ui.value)
    return (cal,)


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 3. The glide drag polar from the accelerometers

    With the motors off, the only forces besides gravity are aerodynamic, and the accelerometers
    measure exactly those (specific force $\mathbf f$, gravity excluded). The aerodynamic force is
    $m\mathbf f$; rotating it into wind axes with the angle of attack α:

    $$L = m\,(f_x \sin\alpha - f_z\cos\alpha), \qquad D = -m\,(f_x\cos\alpha + f_z\sin\alpha)$$

    $$C_L = \frac{L}{\tfrac12\rho V^2 S}, \qquad C_D = \frac{D}{\tfrac12\rho V^2 S}, \qquad \frac{D}{L} \approx \alpha + \frac{f_x}{f_z}$$

    - **No sink rate is needed**, so rising and sinking air do not enter directly (only through
      the angle of attack).
    - **α is the weak point.** $D/L$ is about 0.05–0.07, so 1° of α (0.017 rad) is 25–35% of the
      drag.

    The points are bin medians in $C_L$ (bins 0.05 wide, at least 15 samples), and the bars the
    inter-quartile range of the samples in each bin: the scatter, not the uncertainty of the median.
    """)
    return


@app.cell
def _(CL_EDGES, S, cal, fm, glides):
    coeffs = {
        (fl, a): fm.glide_coefficients(glides[glides.flight == fl], S, a, cal)
        for fl in ("Sep", "Aug") for a in ("vane", "kinematic")
    }
    polars = {k: fm.binned(v, "CL", CL_EDGES) for k, v in coeffs.items()}
    return coeffs, polars


@app.cell
def _(AUG, KIN, SEP, coeffs, go, iqr_trace, make_subplots, polars, style):
    _f = make_subplots(rows=1, cols=2, horizontal_spacing=0.1,
                       subplot_titles=("September (props folded)", "August (props freewheeling)"))
    for _j, _fl in enumerate(("Sep", "Aug")):
        _a = coeffs[(_fl, "vane")]
        _a = _a[_a.CL.between(0.05, 0.8) & _a.CD.between(0, 0.08)]
        _f.add_trace(go.Histogram2d(x=_a.CL, y=_a.CD, nbinsx=50, nbinsy=50, colorscale="Greys", showscale=False,
                                    hoverinfo="skip"), 1, _j + 1)
        _c = SEP if _fl == "Sep" else AUG
        for _m, _col, _dash in (("vane", _c, None), ("kinematic", KIN, "dot")):
            _t = iqr_trace(polars[(_fl, _m)], "CL", "CD", f"{_fl}, {_m} α", _col, _dash)
            _f.add_trace(_t, 1, _j + 1)
    style(_f, None, None, None, height=460)
    _f.update_xaxes(title="Lift coefficient C_L", range=[0.1, 0.75])
    _f.update_yaxes(title="Drag coefficient C_D", range=[0.0, 0.07])
    _f
    return


@app.cell
def _(fm, mo, np, polars):
    _rows = []
    for (_fl, _m), _b in polars.items():
        _ld = _b.CL / _b.CD
        _best = f"{np.nanmax(_ld):.1f} at C_L {_b.CL.iloc[int(np.nanargmax(_ld))]:.2f}" if _m == "vane" else "not reliable"
        _rows.append(f"| {_fl} | {_m} | {fm.cruise_cd(_b):.4f} | {_best} |")
    mo.md(
        "| Flight | α from | Mean C_D at C_L 0.15–0.40 (cruise, about 13–20 m/s) | Best L/D of the bin medians |\n|---|---|---|---|\n"
        + "\n".join(_rows)
        + "\n\nKinematic α assumes still air, so on a windy day with thermals it scatters widely and its medians "
        "at high $C_L$ (slow flight, low sink) are not reliable. August sits above September at every $C_L$ by "
        "both methods: the freewheeling props."
    )
    return


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 4. Sink rate, and drag from energy

    The second method needs no angle of attack. In a glide the drag power is the rate at which the
    aircraft loses energy. With the **energy height** $h_e = h + V^2/2g$,

    $$D\,V = -m g\,\dot h_e, \qquad \dot h_e = \dot h + \frac{V\dot V}{g}$$

    so the **total-energy sink rate** $w = -\dot h_e$ gives $C_D = \dfrac{2 m g\, w}{\rho V^3 S}$, with
    lift taken as the weight ($C_L = mg/qS$; turns are already removed). The $V\dot V/g$ term corrects
    for the glides speeding up and slowing down.

    **The catch is the air.** Rising or sinking air adds straight to $w$. The aircraft sinks at only
    0.5–1 m/s below 13 m/s, where a weak thermal is the same size, so the slow end is dominated by the
    air; above about 16 m/s it sinks at 1.5–3 m/s and the method is useful. Medians over many glides
    average some of it out.

    **Per glide**, the same idea gives a glide ratio that uses nothing but height, airspeed and time:
    distance flown through the air ÷ energy height lost, over each continuous glide of at least 8 s.
    """)
    return


@app.cell
def _(S, V_EDGES, cal, fm, glides):
    sink = {fl: fm.sink_coefficients(glides[glides.flight == fl], S, cal) for fl in ("Sep", "Aug")}
    sink_binned = {fl: fm.binned(v, "V", V_EDGES, value="sink") for fl, v in sink.items()}
    sink_polar = {fl: fm.binned(v, "V", V_EDGES, value="CD") for fl, v in sink.items()}
    per_glide = fm.glide_energy(glides, cal=cal)
    return per_glide, sink_binned, sink_polar


@app.cell
def _(AUG, SEP, go, iqr_trace, make_subplots, per_glide, sink_binned, style):
    _f = make_subplots(rows=1, cols=2, horizontal_spacing=0.1,
                       subplot_titles=("Total-energy sink rate (bin medians, IQR)", "Glide ratio of each glide, from energy"))
    for _fl, _c in (("Sep", SEP), ("Aug", AUG)):
        _f.add_trace(iqr_trace(sink_binned[_fl], "V", "sink", f"{_fl} glides", _c), 1, 1)
        _g = per_glide[per_glide.flight == _fl]
        _f.add_trace(go.Scatter(x=_g.V, y=_g.LD, mode="markers", name=f"{_fl}, one glide (size = duration)",
                                marker=dict(color=_c, size=4 + _g.duration / 3, opacity=0.75, line=dict(color="white", width=1)),
                                customdata=_g[["duration", "dh_e"]],
                                hovertemplate="V %{x:.1f} m/s, L/D %{y:.1f}<br>%{customdata[0]:.0f} s, "
                                              "Δh_e %{customdata[1]:.0f} m<extra></extra>"), 1, 2)
    style(_f, None, None, None, height=440)
    _f.update_xaxes(title="Airspeed (m/s)")
    _f.update_yaxes(title="Sink rate w (m/s)", range=[0, 4.5], row=1, col=1)
    _f.update_yaxes(title="Distance / energy height lost", range=[0, 40], row=1, col=2)
    _f
    return


@app.cell
def _(SEP, SINK, go, iqr_trace, polars, sink_polar, style):
    _f = go.Figure([
        iqr_trace(polars[("Sep", "vane")], "CL", "CD", "Sep, accelerometers + vane α", SEP),
        iqr_trace(sink_polar["Sep"], "CL", "CD", "Sep, from sink rate (binned by airspeed)", SINK, "dot"),
    ])
    style(_f, "September drag polar by two independent methods", "C_L", "C_D", height=400)
    _f.update_xaxes(range=[0.1, 0.65])
    _f.update_yaxes(range=[0, 0.06])
    _f
    return


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    The two methods agree on the fast half of the polar, where the energy method is reliable. Below
    about 13 m/s ($C_L$ above about 0.35) the sink-rate medians drop: the September day was windy and
    thermally, and slow glides were held in rising air for longer. Neither method is good there.

    ## 5. Lift slope

    α against $C_L$ in the linear range ($C_L$ < 0.45) gives the trimmed lift slope. The **gain** of
    the forward vane (1.0) can be checked this way; the **offset** cannot, because the offset was
    partly set by matching an older AVL $C_L$–α curve, so the vane's α at a given $C_L$ is not an
    independent measurement.
    """)
    return


@app.cell
def _(INK, KIN, SEP, go, mo, np, polars, style):
    _f = go.Figure()
    _txt = []
    for _m, _c in (("vane", SEP), ("kinematic", KIN)):
        _b = polars[("Sep", _m)]
        _k = _b[_b.CL.between(0.12, 0.45)]
        _slope, _icpt = np.polyfit(_k.alpha, _k.CL, 1)
        _txt.append(f"{_m} α: {_slope:.3f} per degree ({np.degrees(_slope):.2f} per radian), C_L = 0 at α = {-_icpt / _slope:+.2f}°")
        _f.add_trace(go.Scatter(x=_b.CL, y=_b.alpha, mode="lines+markers", name=f"Sep, {_m} α",
                                line=dict(color=_c), marker=dict(size=7)))
    style(_f, "September: angle of attack against C_L (bin medians)", "C_L", "α (deg)", height=380)
    _f.update_layout(legend=dict(font=dict(color=INK)))
    mo.vstack([_f, mo.md("Fitted lift slope, C_L 0.12–0.45: " + "; ".join(_txt) + ".")])
    return


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 6. How sure are the glide drag numbers?

    The table moves one input at a time from the controls' setting and shows the September cruise
    drag (vane α, mean $C_D$ at $C_L$ 0.15–0.40) and where $L/D$ peaks. The pitot scale is the
    September wind-triangle fit; ±1° on the vane is about what its comparison with kinematic α allows (the
    histogram on the right).
    """)
    return


@app.cell
def _(CL_EDGES, S, cal, fm, glides, mo, np, pd, pitot):
    from dataclasses import replace as _replace

    _sep = glides[glides.flight == "Sep"]

    def _cruise(c, alpha="vane"):
        b = fm.binned(fm.glide_coefficients(_sep, S, alpha, c), "CL", CL_EDGES)
        ld = (b.CL / b.CD)[b.CL < 0.6]
        return fm.cruise_cd(b), float(np.nanmax(ld))

    _scale = float(pitot.set_index("flight").loc["Sep", "scale"])
    _cases = [
        ("as set above", cal, "vane"),
        ("vane offset −1°", _replace(cal, dalpha=cal.dalpha - 1), "vane"),
        ("vane offset +1°", _replace(cal, dalpha=cal.dalpha + 1), "vane"),
        (f"pitot scale {_scale:.2f} (Sep wind triangle)", _replace(cal, pitot_scale=_scale), "vane"),
        ("mass −0.2 kg", _replace(cal, mass=cal.mass - 0.2), "vane"),
        ("mass +0.2 kg", _replace(cal, mass=cal.mass + 0.2), "vane"),
        ("kinematic α instead of the vane", cal, "kinematic"),
    ]
    _base = _cruise(cal)[0]
    sensitivity = pd.DataFrame(
        [dict(case=n, cruise_CD=_cruise(c, a)[0], change=_cruise(c, a)[0] - _base, best_LD=_cruise(c, a)[1])
         for n, c, a in _cases]
    )
    mo.vstack([
        mo.ui.table(sensitivity.round(4), selection=None, show_column_summaries=False),
        mo.md(
            f"Root-sum-square of the vane (±1°), pitot ({_scale:.2f}) and mass (±0.2 kg) changes: about "
            f"**±{np.sqrt(sensitivity.change.iloc[1:3].abs().mean()**2 + sensitivity.change.iloc[3]**2 + sensitivity.change.iloc[4:6].abs().mean()**2):.4f}** "
            f"in cruise C_D, against a cruise C_D of about {_base:.3f}. The vane dominates. The flight test review put "
            "the measurement at ±0.004. (Best L/D is over C_L below 0.6; the kinematic one is not reliable there.)"
        ),
    ])
    return


@app.cell
def _(KIN, coeffs, go, make_subplots, mo, pitot, style):
    _s = coeffs[("Sep", "vane")].alpha - coeffs[("Sep", "kinematic")].alpha
    _f = make_subplots(rows=1, cols=1)
    _f.add_trace(go.Histogram(x=_s, xbins=dict(start=-6, end=6, size=0.25), marker_color=KIN, showlegend=False))
    _f.add_vline(x=float(_s.median()), line=dict(dash="dot"), annotation_text=f"median {_s.median():+.2f}°")
    style(_f, "September: vane α minus kinematic α", "deg", "Samples", height=300)
    mo.hstack([
        _f,
        mo.vstack([
            mo.md("**Wind-triangle pitot scale** (GPS ground velocity against pitot airspeed, all glide samples). "
                  "Above 1 means the pitot reads low. The September fit was in strong wind."),
            mo.ui.table(pitot[["flight", "wind_speed", "scale", "scale_first_half", "scale_second_half", "rms"]].round(3),
                        selection=None, show_column_summaries=False),
        ]),
    ], widths=[1, 1])
    return


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 7. Powered flight: power against airspeed, and the overall efficiency

    In powered flight the measured quantities are the **electrical power** to the two motors (the
    sum of the two ESC battery monitors; the other two monitors are the solar inputs), the airspeed,
    the climb rate and the normal acceleration. Thrust is not measured, and no vane was logged.

    The flight is cut into 8 s windows, and a window is kept if its power is steady (standard
    deviation under a quarter of the mean, mean over 40 W) and its airspeed too (standard deviation
    under 1.5 m/s). In each window the power goes into drag and into changing the energy:

    $$\eta\,P_\text{elec} = T V = D V + \dot E, \qquad \dot E = m\,(g\,\dot h + V\dot V)$$

    So the flights measure only $D/\eta$: drag and efficiency can't be told apart without one of them
    from somewhere else. Here **the drag comes from the September glide polar** (accelerometers and
    vane, props folded), looked up at each sample's $C_L = -m f_z / qS$. That assumes the airframe has the
    same drag with the props turning as with them folded: no slipstream drag on the pod and wing. The
    next notebook does the same with the predicted drag.
    """)
    return


@app.cell
def _(S, cal, fm, np, polars, powered):
    windows = fm.power_windows(powered, S, cal)
    _p = polars[("Sep", "vane")]
    _cl, _cd = _p.CL.to_numpy(), _p.CD.to_numpy()
    _p25, _p75 = _p.CD25.to_numpy(), _p.CD75.to_numpy()
    windows["DV_glide"] = fm.window_drag_power(powered, windows, lambda c: np.interp(c, _cl, _cd), S, cal)
    windows["eta_glide"] = (windows.DV_glide + windows.Edot) / windows.P
    windows["outside_glide_polar"] = (windows.CL < _cl.min()) | (windows.CL > _cl.max())
    glide_polar_ends = (lambda c: np.interp(c, _cl, _p25), lambda c: np.interp(c, _cl, _p75))
    return glide_polar_ends, windows


@app.cell
def _(GREY, S, SEP, cal, fm, glide_polar_ends, go, make_subplots, mo, pd, powered, style, windows):
    _lo = fm.window_drag_power(powered, windows, glide_polar_ends[0], S, cal)
    _hi = fm.window_drag_power(powered, windows, glide_polar_ends[1], S, cal)
    eta_measured = dict(
        likely=(windows.DV_glide + windows.Edot).sum() / windows.P.sum(),
        low=(_lo + windows.Edot).sum() / windows.P.sum(),
        high=(_hi + windows.Edot).sum() / windows.P.sum(),
    )
    _level = windows[windows.vz.abs() < 0.3]
    _f = make_subplots(rows=1, cols=2, horizontal_spacing=0.1, column_widths=[0.55, 0.45],
                       subplot_titles=("Electrical power to the motors", "η = (D V + Ė) / P, drag from the glides"))
    _p = powered[powered.P_motor > 20]
    _f.add_trace(go.Histogram2d(x=_p.V * cal.pitot_scale, y=_p.P_motor, nbinsx=50, nbinsy=50, colorscale="Greys",
                                showscale=False, hoverinfo="skip"), 1, 1)
    _f.add_trace(go.Scatter(x=windows.V, y=windows.P, mode="markers", name="steady 8 s windows",
                            marker=dict(color=GREY, size=7)), 1, 1)
    _f.add_trace(go.Scatter(x=_level.V, y=_level.P, mode="markers", name="level windows (|climb| < 0.3 m/s)",
                            marker=dict(color=SEP, size=9, line=dict(color="white", width=1))), 1, 1)
    _f.add_trace(go.Scatter(x=windows.V, y=windows.eta_glide, mode="markers", name="η per window",
                            marker=dict(color=SEP, size=8, line=dict(color="white", width=1)),
                            customdata=windows[["P", "Edot", "CL"]],
                            hovertemplate="V %{x:.1f} m/s, η %{y:.2f}<br>P %{customdata[0]:.0f} W, Ė %{customdata[1]:.0f} W, "
                                          "C_L %{customdata[2]:.2f}<extra></extra>"), 1, 2)
    _f.add_hline(y=eta_measured["likely"], line=dict(dash="dot"), row=1, col=2,
                 annotation_text=f"all windows: {eta_measured['likely']:.2f}", annotation_position="top left")
    style(_f, None, None, None, height=440)
    _f.update_xaxes(title="Airspeed (m/s)", range=[9, 24])
    _f.update_yaxes(title="Power (W)", range=[0, 450], row=1, col=1)
    _f.update_yaxes(title="η", range=[0, 1.2], row=1, col=2)
    _byv = windows.groupby(pd.cut(windows.V, [9, 13, 15, 17, 19, 21, 24]), observed=True).agg(
        windows=("V", "size"), V=("V", "mean"), P=("P", "mean"), thrust_N=("DV_glide", "mean"), eta=("eta_glide", "median"))
    _byv["thrust_N"] = (_byv.thrust_N / _byv.V)
    mo.vstack([
        _f,
        mo.md(
            f"""
    **{len(windows)} steady windows**, {len(_level)} of them level. The overall efficiency, weighting each
    window by its power (Σ(D V + Ė) / ΣP), is **η = {eta_measured['likely']:.2f}**, or
    {eta_measured['low']:.2f}–{eta_measured['high']:.2f} with the glide drag at the inter-quartile ends of its bins
    (the glide polar's own calibration uncertainty, §6, comes on top). {int(windows.outside_glide_polar.sum())} windows have a
    $C_L$ outside the glide polar and use its end value. By airspeed (median η per window):
            """
        ),
        mo.ui.table(_byv.reset_index(drop=True).round(2), selection=None, show_column_summaries=False),
    ])
    return (eta_measured,)


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    The efficiency is lowest at low speed, where the thrust needed is only a couple of newtons per
    motor and the motors and ESCs run far below their design point. Each window's η is noisy: a
    change of 0.1 m/s in climb rate over 8 s is 4–5 W of $\dot E$, a large share of a 50–100 W drag
    power, so only the power-weighted total and the medians by speed mean much.

    ## 8. Kenya: power at altitude, and solar input

    MACE0 V1 flew for an hour at about 1865 m and 30 °C. Its mass is not known, so this is a rough
    check. At a given equivalent airspeed (the pitot measures roughly EAS) the drag is the same as at
    sea level, but the power is higher by $1/\sqrt\sigma$, with $\sigma = \rho/\rho_0$ from the GPS
    altitude and the measured air temperature. Medians over the whole hour include climbs, turns and
    thermals.
    """)
    return


@app.cell
def _(SEP, fm, go, kenya, make_subplots, mo, np, pd, powered, style):
    _rho = fm.kenya_density(kenya)
    sigma_kenya = float(np.nanmedian(_rho / 1.225))
    _k = kenya[kenya.V.between(8, 18)]
    kenya_binned = _k.groupby(pd.cut(_k.V, np.arange(8, 18.1, 1)), observed=True).agg(
        V=("V", "median"), P=("P_motor", "median"), P25=("P_motor", lambda x: x.quantile(0.25)),
        P75=("P_motor", lambda x: x.quantile(0.75)), n=("V", "size")).query("n > 30").reset_index(drop=True)
    solar_measured = {"UK, August, in flight": float(powered.P_solar.median()),
                      "Kenya, in flight": float(kenya.P_solar.median())}
    _f = make_subplots(rows=1, cols=2, horizontal_spacing=0.12, column_widths=[0.6, 0.4],
                       subplot_titles=(f"Kenya motor power by EAS (σ = {sigma_kenya:.2f})", "Solar input, median in flight"))
    _f.add_trace(go.Scatter(x=kenya_binned.V, y=kenya_binned.P, mode="lines+markers", name="Kenya (median, IQR)",
                            line=dict(color=SEP), error_y=dict(type="data", symmetric=False,
                                                               array=kenya_binned.P75 - kenya_binned.P,
                                                               arrayminus=kenya_binned.P - kenya_binned.P25)), 1, 1)
    _f.add_trace(go.Bar(x=list(solar_measured), y=list(solar_measured.values()), marker_color=["#e07b39", SEP],
                        text=[f"{v:.0f} W" for v in solar_measured.values()], textposition="outside", showlegend=False), 1, 2)
    style(_f, None, None, None, height=400)
    _f.update_xaxes(title="EAS (m/s)", row=1, col=1)
    _f.update_yaxes(title="Motor power (W)", range=[0, 260], row=1, col=1)
    _f.update_yaxes(title="Solar power (W)", range=[0, 180], row=1, col=2)
    mo.vstack([_f, mo.md(
        "Solar input depends on the day and the place: it is a measurement of the sun as much as of the cells."
    )])
    return kenya_binned, sigma_kenya, solar_measured


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 9. Summary of the measurements
    """)
    return


@app.cell
def _(cal, eta_measured, fm, mo, pd, per_glide, polars, sink_binned, solar_measured, windows):
    _sv = polars[("Sep", "vane")]
    _av = polars[("Aug", "vane")]
    _cr = fm.cruise_cd
    _ld = (_sv.CL / _sv.CD)
    _s = sink_binned["Sep"]
    _fast = _s[_s.V.between(16, 21)]
    _g = per_glide[(per_glide.flight == "Sep") & (per_glide.V > 15)]
    _lvl = windows[windows.vz.abs() < 0.3]
    summary = pd.DataFrame([
        ("Cruise C_D, Sep (props folded), C_L 0.15–0.40", f"{_cr(_sv):.4f}", "accelerometers + vane", "±0.004 (vane offset, pitot scale)"),
        ("Cruise C_D, Aug (props freewheeling)", f"{_cr(_av):.4f}", "accelerometers + vane", "as above; different vane fit"),
        ("Aug − Sep, freewheeling props", f"{_cr(_av) - _cr(_sv):+.4f}", "difference of the two", "partly cancels the calibration"),
        ("Best L/D, Sep (bin medians)", f"{_ld.max():.1f} at C_L {_sv.CL.iloc[int(_ld.argmax())]:.2f}", "accelerometers + vane", "slow end only from the vane"),
        ("Sink rate, Sep, 16–21 m/s", ", ".join(f"{r.sink:.2f} at {r.V:.1f}" for r in _fast.itertuples()), "energy height", "air movement"),
        ("Glide ratio, Sep glides above 15 m/s", f"median {_g.LD.median():.1f} ({len(_g)} glides)", "energy per glide", "air movement"),
        ("Level-flight power", ", ".join(f"{r.P:.0f} W at {r.V:.1f}" for r in _lvl.sort_values('V').iloc[:: max(1, len(_lvl) // 5)].itertuples()), "ESC monitors", "few slow windows"),
        ("Overall η = (D V + Ė)/P", f"{eta_measured['likely']:.2f} ({eta_measured['low']:.2f}–{eta_measured['high']:.2f})", "glide drag + energy", "drag polar; slipstream ignored"),
        ("Solar input, UK August", f"{solar_measured['UK, August, in flight']:.0f} W", "solar monitors", "day and place"),
    ], columns=["quantity", "measured", "method", "main uncertainty"])
    mo.vstack([
        mo.md(f"With mass {cal.mass:.2f} kg, pitot scale {cal.pitot_scale:.2f} and vane offset change {cal.dalpha:+.1f}°:"),
        mo.ui.table(summary, selection=None, show_column_summaries=False, wrapped_columns=["measured"]),
    ])
    return


if __name__ == "__main__":
    app.run()
