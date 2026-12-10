import marimo

__generated_with = "0.24.2"
app = marimo.App(width="medium", app_title="How the performance prediction works")


@app.cell
def _():
    import contextlib
    import io
    import sys
    from dataclasses import replace

    import marimo as mo
    import numpy as np
    import pandas as pd
    import plotly.graph_objects as go
    from loguru import logger
    from plotly.subplots import make_subplots

    sys.path.insert(0, str(mo.notebook_dir()))
    import mace0

    from acdesign.atmosphere import Atmosphere
    from acdesign.avl.avl_runner import run_avl
    from acdesign.avl.parse_avl_output import parse_strip_force_df, parse_total_forces
    from acdesign.performance.drag import combine_ranges
    from acdesign.performance.propeller import TablePropeller
    from acdesign.performance.propulsion import DCMotor, FactorMotor, PropulsionSystem
    from acdesign.solar_wing import assess_solar_performance

    # The library logs every strip outside the polar data; the notebook shows the flags instead
    logger.remove()
    logger.add(sys.stderr, level="ERROR")

    G = 9.81
    aircraft = mace0.aircraft
    WORKSPACE = mo.notebook_dir() / "avl_workspace" / "pipeline_notebook"
    BLUE, ORANGE, GREEN, VIOLET, GREY, INK = "#1f6fb4", "#e07b39", "#3a9d5d", "#7b4fc9", "#8c8c8c", "#222222"

    def style(fig, title=None, x=None, y=None, height=420):
        fig.update_layout(
            template="simple_white", height=height, hovermode="closest",
            title=dict(text=title, x=0.01, font=dict(size=15)) if title else None,
            margin=dict(l=60, r=20, t=50 if title else 20, b=50),
            legend=dict(orientation="h", x=0, y=-0.2),
        )
        fig.update_xaxes(showgrid=True, gridcolor="#ececec", title=x)
        fig.update_yaxes(showgrid=True, gridcolor="#ececec", title=y)
        return fig

    def band(fig, x, likely, low, high, colour, name, row=None, col=None, dash=None):
        """A likely line with a shaded low-high band behind it."""
        rgb = tuple(int(colour[i : i + 2], 16) for i in (1, 3, 5))
        kw = dict(row=row, col=col) if row else {}
        fig.add_trace(go.Scatter(x=x, y=high, mode="lines", line=dict(width=0), showlegend=False,
                                 hoverinfo="skip", legendgroup=name), **kw)
        fig.add_trace(go.Scatter(x=x, y=low, mode="lines", line=dict(width=0), fill="tonexty",
                                 fillcolor="rgba({},{},{},0.18)".format(*rgb), name=f"{name}, low-high",
                                 hoverinfo="skip", legendgroup=name), **kw)
        fig.add_trace(go.Scatter(x=x, y=likely, mode="lines+markers", name=name, legendgroup=name,
                                 line=dict(color=colour, dash=dash), marker=dict(size=5)), **kw)
        return fig

    return (
        Atmosphere,
        BLUE,
        DCMotor,
        FactorMotor,
        G,
        GREEN,
        GREY,
        INK,
        ORANGE,
        PropulsionSystem,
        TablePropeller,
        VIOLET,
        WORKSPACE,
        aircraft,
        assess_solar_performance,
        band,
        combine_ranges,
        contextlib,
        go,
        io,
        mace0,
        make_subplots,
        mo,
        np,
        parse_strip_force_df,
        parse_total_forces,
        pd,
        replace,
        run_avl,
        style,
    )


@app.cell(hide_code=True)
def _(aircraft, mo):
    _p = aircraft.propulsion
    mo.md(rf"""
    # How the performance prediction works

    This notebook follows `acdesign`'s performance prediction step by step on a real aircraft,
    **MACE0** (`mace0.py` in this folder), and shows the numbers that come out of each step. The
    same code makes the MACE2 sweeps and `aircraft_performance_summary.md`.

    | Step | What it gives | Code |
    |---|---|---|
    | 1. Geometry | wing and tail panels, airfoils, surface condition, mass | `Aircraft`, `Wings`, `Wing`, `WingPanel`, `SolarWing` |
    | 2. Operating point | the lift coefficient needed at a speed and altitude | `Atmosphere` |
    | 3. AVL | trim, angle of attack, the lift on each spanwise strip and the induced drag | `Aircraft.dump_avl`, `run_avl` |
    | 4. Profile drag | the 2D drag of each strip from the UIUC wind-tunnel polars, interpolated | `UIUCPolar`, `Aircraft.section_coefficients` |
    | 5. Drag items | pod, booms, junctions, gaps, antennas…, each with a likely value, a low–high range and a source | `DragItem` |
    | 6. Total drag and its range | the build-up, the root-sum-square range and the (zero) flight calibration | `Aircraft.drag_build_up`, `FlightCalibration` |
    | 7. Airspeed sweep | drag and power at every speed | `Aircraft.airspeed_sweep` |
    | 8. Fast model | the same sweep from one AVL run, in about a second | `LinearAVLModel` |
    | 9. Propulsion | electrical power from drag, with the prop and motor losses and their range | `MomentumPropeller`, `TablePropeller`, `FactorMotor`, `DCMotor`, `PropulsionSystem` |
    | 10. Solar power | power from the cells on the wing | `SolarWing` |
    | 11. Mission | climb, maximum solar-only speed, endurance with and without sun | `assess_solar_performance` |

    /// admonition | The propulsion hardware is a placeholder
        type: warning

    The props and motors MACE0 actually flies are not confirmed yet
    (`docs/tasks/propulsion-hardware.md`). Until they are, MACE0 is modelled with
    **{_p.n} × {_p.propeller.diameter / 0.0254:.0f}×{_p.propeller.pitch / 0.0254:.0f} inch props** as a
    `MomentumPropeller` (momentum theory times a profile efficiency of
    {_p.propeller.profile_efficiency[1]:.2f}, range {_p.propeller.profile_efficiency[0]:.2f}–{_p.propeller.profile_efficiency[2]:.2f})
    and a **`FactorMotor` of {_p.motor.factor:.2f}** (range {_p.motor.factor_range[0]:.2f}–{_p.motor.factor_range[2]:.2f})
    for motor and ESC together. Every power figure below depends on those assumptions.
    ///

    Each step runs live except the airspeed sweep in step 7, which is read from the sweep `mace0.py`
    wrote (`airspeed_sweep_sl.csv`); step 7 checks the live point against it. The AVL run in step 3
    takes about half a minute.
    """)
    return


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 1. Geometry

    An `Aircraft` is a list of components (`Wings`), each a group of `Wing`s placed at an offset, and
    each `Wing` is a list of `WingPanel`s from root to tip. A panel has a span, a chord and leading edge
    along its span, dihedral, airfoils at one or more spanwise stations, an optional control surface and
    a **surface condition**, which says which of the airfoil's polars its profile drag comes from.

    MACE0's wing is a `SolarWing`: a straight inner panel and an elliptical outer panel, sized to carry
    a whole number of 0.13 m solar cells. The 0.29 m chord takes two cells with 15 mm clear at each
    edge, so the inner panel has two cells per row and the elliptical panel, narrower than that from
    its root, one. A wing covered in cells gets the `tripped` surface condition
    (the UIUC SG6041 polar measured with a zig-zag trip), because the cell edges are unlikely to let the
    flow stay laminar. The tails are clean SD8020. Axes are AVL's: x aft, y right, z up.
    """)
    return


@app.cell
def _(aircraft, mo, np, pd):
    _y = np.linspace(0, 1, 201)
    _rows = []
    for _c in aircraft.components:
        for _w in _c.wings:
            for _i, _p in enumerate(_w.panels):
                _rows.append(dict(
                    wing=_w.name, panel=_i,
                    wing_position=f"({(_c.offset + _w.offset).x[0]:.2f}, {(_c.offset + _w.offset).y[0]:.2f}, {(_c.offset + _w.offset).z[0]:.2f})",
                    span_m=_p.b, area_m2=np.trapezoid(_p.C(_y), _y) * _p.b * (2 if _p.sym else 1), root_chord_m=_p.C(0), tip_chord_m=_p.C(1),
                    mirrored=_p.sym, airfoils=", ".join(a.name for a in _p.airfoils.values()),
                    surface=_p.surface.name, control=_p.control.name if _p.control else "",
                ))
    geometry_table = pd.DataFrame(_rows)
    mo.vstack([
        mo.md(
            f"**Reference values** (from the main wing): area S = {aircraft.S:.3f} m², span b = "
            f"{aircraft.b:.2f} m, mean chord c = {aircraft.C:.3f} m, aspect ratio "
            f"{aircraft.b**2 / aircraft.S:.1f}. Mass {aircraft.mass.m[0]:.1f} kg; moments about "
            f"x = {aircraft.reference_point.x[0]:.2f} m."
        ),
        mo.ui.table(geometry_table.round(3), selection=None, show_column_summaries=False),
    ])
    return


@app.cell
def _(aircraft, go, mace0, mo, style):
    _f = go.Figure()
    for _t in aircraft.plot().data:
        _t.showlegend = False
        _f.add_trace(_t)
    style(_f, "MACE0 as AVL sees it (x aft, y right, z up)", height=480)
    _f.update_scenes(aspectmode="data", camera=dict(eye=dict(x=-1.6, y=-1.6, z=1.1)))
    _s = mace0.main_wing.plot()
    _s.update_layout(template="simple_white", height=300, showlegend=False,
                     title=dict(text=f"The {mace0.main_wing.npanels} solar cells on the wing", x=0.01, font=dict(size=15)),
                     margin=dict(l=40, r=20, t=50, b=40))
    _s.update_yaxes(scaleanchor="x")
    mo.vstack([_f, _s])
    return


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 2. The operating point

    In steady level flight lift equals weight, so the lift coefficient the aircraft must fly at is

    $$C_L = \frac{n\,m g}{\tfrac12 \rho V^2 S}$$

    with load factor $n$ = 1. Density $\rho$ and viscosity $\mu$ come from the standard atmosphere
    table (`Atmosphere.alt`); the viscosity sets each strip's Reynolds number, $Re = \rho V c / \mu$,
    which is what the airfoil polars are looked up at.

    Pick the speed for the worked point. Changing it reruns AVL (about half a minute).
    """)
    return


@app.cell
def _(mo):
    speed = mo.ui.dropdown({f"{u} m/s": u for u in (10, 12, 15, 18, 21)}, value="15 m/s",
                           label="Worked point airspeed, sea level")
    speed
    return (speed,)


@app.cell
def _(Atmosphere, G, aircraft, mo, speed):
    atm = Atmosphere.alt(0)
    U = float(speed.value)
    q = 0.5 * atm.rho * U**2
    cl_req = aircraft.mass.m[0] * G / (q * aircraft.S)
    mo.md(
        f"At sea level ρ = {atm.rho:.4f} kg/m³ and μ = {atm.mu:.3e} Pa s. At {U:.0f} m/s the dynamic "
        f"pressure is q = {q:.1f} Pa, so **C_L = {aircraft.mass.m[0]:.1f} × {G} / ({q:.1f} × "
        f"{aircraft.S:.3f}) = {cl_req:.3f}**. The wing root (chord {aircraft.wing.wings[0].panels[0].C(0):.2f} m) "
        f"flies at Re = {atm.rho * U * aircraft.wing.wings[0].panels[0].C(0) / atm.mu:,.0f}."
    )
    return U, atm, cl_req, q


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 3. AVL: trim, lift distribution and induced drag

    AVL is a vortex-lattice program: each lifting surface is split into chordwise × spanwise
    horseshoe vortices (12 × 20 per panel by default, `FINE`), and their strengths are solved so the
    flow is tangent to the camber line at each panel's control point. `Aircraft.dump_avl` writes the
    geometry file; each section takes its camber from the airfoil's coordinates and its lift slope
    (`CLAF`) from the polar at that section's Re, so the file is valid for one speed.

    `Aircraft.calculate_drag` then asks AVL for the trimmed state at the required $C_L$: angle of
    attack set by `a c <CL>`, elevator trimming the pitching moment and rudder the yawing moment to zero.
    AVL returns the total forces (α, control deflections, induced drag from the Trefftz plane) and the
    **strip forces**: the lift coefficient $c_l$ and induced drag of each spanwise strip.

    The cell below does exactly what `calculate_drag` does, one call at a time, so the intermediate
    numbers can be shown.
    """)
    return


@app.cell
def _(
    U,
    WORKSPACE,
    aircraft,
    atm,
    cl_req,
    parse_strip_force_df,
    parse_total_forces,
    run_avl,
):
    WORKSPACE.mkdir(parents=True, exist_ok=True)
    _case = f"nb_{U:.0f}"
    geom_lines = aircraft.dump_avl(atm, U, WORKSPACE)
    (WORKSPACE / "geom.avl").write_text("\n".join(geom_lines))
    for _f in ("total", "strip"):
        (WORKSPACE / f"{_f}_forces_{_case}.out").unlink(missing_ok=True)
    run_avl(
        [
            "load geom.avl", "oper", f"a c {cl_req}", *aircraft.trim_commands(), f"N {_case}", "x",
            f"ft total_forces_{_case}.out", f"fs strip_forces_{_case}.out", " ", "QUIT",
        ],
        WORKSPACE,
    )
    totals = parse_total_forces(WORKSPACE / f"total_forces_{_case}.out")
    raw_strips = parse_strip_force_df(WORKSPACE / f"strip_forces_{_case}.out")
    strips = raw_strips.loc[:, ["surface_id", "surface", "Xle", "Yle", "Zle", "Chord", "Area", "cl", "cd"]]
    strips = strips.assign(re=atm.rho * U * strips.Chord / atm.mu)
    converged = abs(totals["CLtot"] - cl_req) <= 1e-3 * cl_req and abs(totals["Cmtot"]) <= 1e-4
    return converged, geom_lines, strips, totals


@app.cell
def _(aircraft, cl_req, converged, geom_lines, mo, strips, totals):
    _ctrl = {k: totals[k] for k in aircraft.controls}
    mo.vstack([
        mo.md(
            f"""
    AVL trimmed at C_L = {totals['CLtot']:.4f} (asked {cl_req:.4f}), Cm = {totals['Cmtot']:.1e}:
    **{"converged" if converged else "NOT converged"}**.

    | | Value |
    |---|---|
    | Angle of attack α | {totals['Alpha']:.2f}° |
    | Control deflections | {", ".join(f"{k} {v:+.2f}°" for k, v in _ctrl.items())} |
    | Induced drag, Trefftz plane (CDff) | {totals['CDff']:.5f} |
    | Induced drag, sum of strips (CDind) | {totals['CDind']:.5f} |
    | Span efficiency e | {totals['e']:.3f} |
    | Strips | {len(strips)} on {strips.surface_id.nunique()} surfaces (mirrored panels are written as two) |

    The drag build-up uses the strip sum (each strip's induced cd × its area / S); AVL's Trefftz-plane
    value is shown for comparison.
            """
        ),
        mo.accordion({"The first 40 lines of geom.avl": mo.md("```\n" + "\n".join(geom_lines[:40]) + "\n```")}),
    ])
    return


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 4. Profile drag of each strip, from the UIUC polars

    AVL has no viscous drag. For each strip, `Aircraft.section_coefficients` takes the strip's $c_l$ and
    $Re$ and looks up the 2D airfoil's drag $c_d$, angle of attack and pitching moment in the
    **UIUC low-speed wind-tunnel polars** of the panel's airfoil, in the polar its surface condition
    picks (`clean` is the airfoil's own polar, `tripped` its tripped one).

    The lookup **interpolates the measured data** (it used to fit a degree-4 polynomial to each table):

    - within each measured Re table, a PCHIP curve of $c_d$ against $c_l$ through the measured points,
      which follows the data and does not overshoot;
    - between tables, linearly in $\log Re$;
    - a $c_l$ outside a table's measured range gives NaN, and the strip is flagged (`cl_in_range`);
    - a $Re$ outside the tables is clipped to the nearest table and flagged (`re_below_range`, or
      `re_in_range` False).

    The profile drag coefficient of the aircraft is the area-weighted sum
    $C_{D,p} = \sum_i c_{d,i}\,A_i / S$.

    The plot shows the two SG6041 polars: the clean one (left) and the tripped one the cell-covered
    wing uses (right). The points are the measured data, the lines the interpolation, and the black
    crosses this operating point's wing strips at their $c_l$.
    """)
    return


@app.cell
def _(aircraft, strips):
    section = aircraft.section_coefficients(strips)
    wing_name = aircraft.wing.wings[0].name
    on_wing = section.surface.str.startswith(wing_name)
    return on_wing, section


@app.cell
def _(INK, go, mace0, make_subplots, np, on_wing, section, style):
    _af = mace0.wing_airfoil
    _polars = {"clean": _af.polar, "tripped": _af.surface_polars["tripped"]}
    _f = make_subplots(rows=1, cols=2, shared_yaxes=True, horizontal_spacing=0.05,
                       subplot_titles=[f"{p.name} ({k})" for k, p in _polars.items()])
    _colours = ["#08306b", "#2171b5", "#4292c6", "#6baed6", "#9ecae1", "#c6dbef"]
    for _j, (_k, _p) in enumerate(_polars.items()):
        _d = _p.drag.loc[_p.drag.to_clmax]
        for _n, (_re, _t) in enumerate(_d.groupby("re")):
            _c = _colours[_n % len(_colours)]
            _f.add_trace(go.Scatter(x=_t.Cd, y=_t.Cl, mode="markers", marker=dict(color=_c, size=5),
                                    name=f"Re {_re:,.0f}", legendgroup=_k, showlegend=True), 1, _j + 1)
            _cl = np.linspace(_t.Cl.min(), _t.Cl.max(), 80)
            _f.add_trace(go.Scatter(x=_p.cl_to_cd.oto(np.full_like(_cl, _re), _cl), y=_cl, mode="lines",
                                    line=dict(color=_c, width=1.5), showlegend=False), 1, _j + 1)
    _w = section.loc[on_wing]
    _f.add_trace(go.Scatter(x=_w.Cd, y=_w.cl, mode="markers", name="wing strips, this point",
                            marker=dict(symbol="x", color=INK, size=7)), 1, 2)
    style(_f, "SG6041 drag polars: measured points and the interpolation", "Section cd", "Section cl", height=480)
    _f.update_xaxes(range=[0, 0.04])
    _f
    return


@app.cell
def _(aircraft, atm, go, make_subplots, on_wing, section, strips, style):
    _w = section.loc[on_wing & (section.Yle >= 0)].sort_values("Yle")
    _f = make_subplots(rows=3, cols=1, shared_xaxes=True, vertical_spacing=0.06,
                       subplot_titles=("Strip lift coefficient and clmax at its Re", "Strip Reynolds number",
                                       "Strip profile cd (interpolated) and induced cd (AVL)"))
    _f.add_trace(go.Scatter(x=_w.Yle, y=_w.cl, mode="lines+markers", name="cl", marker=dict(size=4)), 1, 1)
    _f.add_trace(go.Scatter(x=_w.Yle, y=_w.clmax, mode="lines", name="clmax(Re)", line=dict(dash="dot")), 1, 1)
    _f.add_trace(go.Scatter(x=_w.Yle, y=_w.re, mode="lines+markers", name="Re", marker=dict(size=4)), 2, 1)
    _lowest = aircraft.wing.wings[0].panels[0].section_polar(aircraft.wing.wings[0].panels[0].airfoils[0]).drag.re.min()
    _f.add_hline(y=_lowest, line=dict(dash="dash", color="#c0392b"), row=2, col=1,
                 annotation_text=f"lowest tripped table, Re {_lowest:,.0f}", annotation_position="bottom left")
    _below = _w[_w.re_below_range]
    _f.add_trace(go.Scatter(x=_below.Yle, y=_below.re, mode="markers", name="Re below the data (clipped, flagged)",
                            marker=dict(color="#c0392b", size=8)), 2, 1)
    _f.add_trace(go.Scatter(x=_w.Yle, y=_w.Cd, mode="lines+markers", name="profile cd", marker=dict(size=4)), 3, 1)
    _f.add_trace(go.Scatter(x=_w.Yle, y=_w.cd, mode="lines+markers", name="induced cd", marker=dict(size=4)), 3, 1)
    style(_f, None, None, None, height=640)
    _f.update_xaxes(title="Spanwise position y (m), right wing", row=3, col=1)
    _f
    return


@app.cell
def _(aircraft, mo, section):
    _area = section.Area.sum()
    _by = section.assign(cdA=section.Cd * section.Area).groupby("surface_condition").agg(
        strips=("Cd", "size"), area=("Area", "sum"), cdA=("cdA", "sum"))
    _rb = section[section.re_below_range]
    _rows = "\n".join(f"| {k} | {int(r.strips)} | {r.area:.3f} | {r.cdA / aircraft.S:.5f} |" for k, r in _by.iterrows())
    _total = (section.Cd * section.Area).sum() / aircraft.S
    mo.md(
        "**Profile drag at this point**\n\n"
        "| Surface condition | Strips | Area (m²) | Profile C_D on S |\n|---|---|---|---|\n"
        f"{_rows}\n| **total** | {len(section)} | {_area:.3f} | **{_total:.5f}** |\n\n"
        f"{len(_rb)} strips ({100 * _rb.Area.sum() / _area:.1f}% of the lifting area) fly below the lowest Re "
        "the polars were measured at: the elliptical wing tips and the smallest tail strips. Their $c_d$ is "
        "taken from the lowest table and the point is flagged `re_below_range` (and `valid` False). Profile "
        "drag rises as Re falls, so this underestimates their drag a little; on this small an area it is a "
        "small error, but the flag is carried to the sweep and to the mission step (step 11).\n\n"
        "AVL's strip induced drag goes negative at the very tip, where the tip vortex turns the local flow "
        "upward; only the sum over the span has a physical meaning."
    )
    return


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 5. The drag items

    Everything that is not a lifting panel is a `DragItem`: a drag area $D/q$ (m²) with a **likely**
    value, **low** and **high** multipliers that bound what it could really be, and a **source** saying
    where the numbers come from. Constructors cover the usual parts:

    - `DragItem.body`: a streamlined body (pod, boom, pole), turbulent flat-plate skin friction times
      Raymer's form factor, plus crossflow drag at angle of attack (`FuseAero`);
    - `DragItem.junctions`: wing-body and tail-boom corners, Hoerner's junction formula;
    - `DragItem.control_gaps`: unsealed hinge gaps;
    - `DragItem.cylinder`: rods across the flow, like antenna whips;
    - a plain number with its own source, for anything else.

    MACE0's items are in `mace0.py`. In coefficient form each is $C_D = (D/q)/S$.
    """)
    return


@app.cell
def _(BLUE, U, aircraft, atm, go, mo, np, style, totals):
    items = aircraft.drag_items_table(atm, U, np.radians(totals["Alpha"]))
    _f = go.Figure(go.Bar(
        x=items.cd, y=items.item, orientation="h", marker_color=BLUE,
        error_x=dict(type="data", symmetric=False, array=items.cd_high - items.cd, arrayminus=items.cd - items.cd_low),
        hovertemplate="%{y}: CD %{x:.5f}<extra></extra>",
    ))
    style(_f, f"Drag items at {U:.0f} m/s: likely value and low-high range", "C_D on the wing area", None, height=360)
    _f.update_yaxes(autorange="reversed")
    _tbl = items.assign(**{c: items[c].map(lambda v: f"{v:.2e}") for c in ["drag_area", "drag_area_low", "drag_area_high"]})
    mo.vstack([
        _f,
        mo.md(f"Total of the items: C_D = **{items.cd.sum():.5f}** (likely). The sources:"),
        mo.ui.table(_tbl[["item", "n", "drag_area", "drag_area_low", "drag_area_high", "source"]],
                    selection=None, show_column_summaries=False, wrapped_columns=["source"]),
    ])
    return (items,)


@app.cell(hide_code=True)
def _(aircraft, mo):
    _c = aircraft.flight_calibration
    mo.md(rf"""
    ## 6. Total drag, its range, and the flight calibration

    `Aircraft.drag_build_up` adds the parts:

    $$C_D = \underbrace{{C_{{D,\text{{profile}}}}}}_{{\text{{polars}}}} + \underbrace{{C_{{D,i}}}}_{{\text{{AVL}}}} + \underbrace{{\sum C_{{D,\text{{item}}}}}}_{{\text{{DragItem}}}} + \underbrace{{C_{{D,\text{{cal}}}}}}_{{\text{{FlightCalibration}}}}$$

    **The range.** Each part has a deviation below and above its likely value: the profile drag of
    each surface condition times its low/high multipliers (clean 0.95–1.25, tripped 0.85–1.10), each
    item times its own, and the calibration's range. Induced drag is taken as exact. The deviations
    are treated as independent errors, so the low and high ends of the total are the likely total minus
    and plus their **root-sum-square** (`combine_ranges`). Stacking every item at its worst at once would
    give a wider and less likely band.

    **The flight calibration** is a separate term so that a number fitted to flight data is never
    mistaken for a prediction. For MACE0 it is **C_D = {_c.cd}** ({_c.source}). The tripped wing polar and
    the drag items now cover what an earlier fitted 0.007 used to
    (`docs/plans/drag-build-up.md`); the comparison notebook shows what the flights say about it.
    """)
    return


@app.cell
def _(U, aircraft, atm, cl_req, converged, section, totals):
    point = aircraft.with_power(
        atm, aircraft.drag_result(atm, U, cl_req, float(totals["Alpha"]), section, f"nb_{U:.0f}", bool(converged))
    )
    # the deviations drag_build_up combines, rebuilt here to show them
    _dev = []
    _prof = section.Cd * section.Area / aircraft.S
    for _s, _part in _prof.groupby(section.surface_condition):
        _dev.append((f"profile, {_s}", (_part * (1 - section.profile_low[_part.index])).sum(),
                     (_part * (section.profile_high[_part.index] - 1)).sum()))
    deviations = _dev
    return deviations, point


@app.cell
def _(
    BLUE,
    GREEN,
    ORANGE,
    VIOLET,
    aircraft,
    combine_ranges,
    deviations,
    go,
    items,
    mo,
    pd,
    point,
    style,
):
    _cal = aircraft.flight_calibration
    _dev = deviations + [(f"item: {r.item}", r.cd - r.cd_low, r.cd_high - r.cd) for r in items.itertuples()]
    _dev.append(("flight calibration", _cal.cd - _cal.low, _cal.high - _cal.cd))
    _dt = pd.DataFrame(_dev, columns=["part", "below", "above"])
    _lo, _hi = combine_ranges(point["cd"], _dt[["below", "above"]].to_numpy())
    _parts = [
        ("Profile, wing (tripped)", point.get("profile_cd_tripped", 0.0), BLUE),
        ("Profile, tails (clean)", point.get("profile_cd_clean", 0.0), "#7fb3e0"),
        ("Induced (AVL)", point["induced_cd"], GREEN),
        ("Drag items", point["parasite_cd"], ORANGE),
        ("Flight calibration", point["calibration_cd"], VIOLET),
    ]
    _f = go.Figure()
    for _name, _v, _c in _parts:
        _f.add_trace(go.Bar(x=["C_D build-up"], y=[_v], name=f"{_name}: {_v:.5f}", marker_color=_c))
    _f.add_trace(go.Scatter(x=["C_D build-up"], y=[point["cd"]], mode="markers", name="total, low-high",
                            marker=dict(color="black", size=1),
                            error_y=dict(type="data", symmetric=False, array=[point["cd_high"] - point["cd"]],
                                         arrayminus=[point["cd"] - point["cd_low"]], color="black", width=30)))
    _f.update_layout(barmode="stack")
    style(_f, None, None, "C_D", height=420)
    _f.update_layout(legend=dict(orientation="v", x=1.02, y=1), margin=dict(r=260))
    mo.vstack([
        _f,
        mo.md(
            f"""
    **C_D = {point['cd']:.5f}**, range **{point['cd_low']:.5f}–{point['cd_high']:.5f}**
    ({100 * (point['cd_low'] / point['cd'] - 1):+.0f}% / {100 * (point['cd_high'] / point['cd'] - 1):+.0f}%).
    L/D = {point['cl'] / point['cd']:.1f}. Drag = {point['cd'] * 0.5 * 1.225 * point['u']**2 * aircraft.S:.2f} N.

    Recomputing the root-sum-square from the deviations below gives {_lo:.5f}–{_hi:.5f}, the same as the library.
    The largest deviations set the band: {", ".join(_dt.assign(m=_dt[["below", "above"]].max(axis=1)).nlargest(3, "m").part)}.
            """
        ),
        mo.accordion({"Each part's deviation below and above its likely C_D": mo.ui.table(
            _dt.assign(below=_dt.below.map("{:.2e}".format), above=_dt.above.map("{:.2e}".format)),
            selection=None, show_column_summaries=False)}),
    ])
    return


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 7. The airspeed sweep

    `Aircraft.airspeed_sweep` repeats steps 2–6 (and the power of step 9) at every speed, one AVL run
    each, and `mace0.py` writes the result to `airspeed_sweep_sl.csv` (and `_9000.csv` at 9000 m). That
    sweep is what the plots below show. At each speed the required $C_L$ changes, so the balance
    between induced drag (falling with speed, $\propto C_L^2$) and profile and parasitic drag (roughly
    constant in $C_D$) changes too.

    Flags on each row: `converged` (AVL trimmed), `cl_in_range` (every strip inside its polar's
    measured $c_l$), `re_below_range` and `re_below_area` (strips below the polar Re and their share of
    the area), `valid` (no strip outside the data), and `max_cl_clmax`, the stall margin of the most
    loaded strip. At 9 m/s the tips are past their measured $c_l$ and the point has no drag.
    """)
    return


@app.cell
def _(U, mo, pd, point):
    sweep = pd.read_csv(mo.notebook_dir() / "airspeed_sweep_sl.csv")
    _row = sweep.loc[(sweep.u - U).abs().idxmin()]
    mo.md(
        f"Check against the committed sweep at {_row.u:.0f} m/s: C_D {_row.cd:.5f} there, "
        f"{point['cd']:.5f} here ({100 * (point['cd'] / _row.cd - 1):+.2f}%); power {_row.power:.1f} W there, "
        f"{point['power']:.1f} W here. A difference means the model changed since the sweep was written: "
        "rerun `mace0.py`."
    )
    return (sweep,)


@app.cell
def _(BLUE, GREEN, ORANGE, band, go, make_subplots, style, sweep):
    _s = sweep.dropna(subset=["cd"])
    _f = make_subplots(rows=1, cols=2, horizontal_spacing=0.1,
                       subplot_titles=("Where the drag comes from", "L/D, likely and low-high"))
    _item_cols = [c for c in _s.columns if c.startswith("cd_") and c not in ("cd_low", "cd_high")]
    for _name, _y, _c in [
        ("Profile, wing", _s.profile_cd_tripped, BLUE), ("Profile, tails", _s.profile_cd_clean, "#7fb3e0"),
        ("Induced", _s.induced_cd, GREEN), ("Drag items", _s[_item_cols].sum(axis=1), ORANGE),
    ]:
        _f.add_trace(go.Scatter(x=_s.u, y=_y, name=_name, stackgroup="cd", line=dict(color=_c, width=0.5)), 1, 1)
    band(_f, _s.u, _s.cl / _s.cd, _s.cl / _s.cd_high, _s.cl / _s.cd_low, "#222222", "L/D", 1, 2)
    style(_f, None, None, None, height=420)
    _f.update_xaxes(title="Airspeed (m/s)")
    _f.update_yaxes(title="C_D (stacked)", row=1, col=1)
    _f.update_yaxes(title="L/D", row=1, col=2)
    _f
    return


@app.cell
def _(mo, sweep):
    mo.ui.table(
        sweep[["u", "cl", "alpha", "cd", "cd_low", "cd_high", "power", "power_low", "power_high", "converged",
               "cl_in_range", "re_below_area", "valid", "max_cl_clmax"]].round(4),
        selection=None, show_column_summaries=False, page_size=16,
    )
    return


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 8. The fast linear model

    A full sweep runs AVL once per speed, and each run is a few seconds. That is too slow for
    exploring designs. AVL is linear, though: with the controls trimming the moments, each strip's
    $c_l$ and the aircraft's α are **affine in $C_L$**, and each strip's induced drag is **quadratic**.
    So `Aircraft.linear_model` runs AVL once, trimmed at five $C_L$ nodes (0 to 1.6), on a coarser
    lattice (`COARSE`, 6 × 8 vortices). Any operating point is then an interpolation of the strip loads
    in $C_L$ followed by the same steps 4–6 and 9: no further AVL runs, so speed, altitude and load
    factor are free.

    What it gives up: the lift slopes are set at one reference speed rather than at each speed's Re,
    so α is off by up to about 1.5° at low speed. Drag hardly moves, because the strip $c_l$
    distribution and the profile drag follow $C_L$, not α.
    """)
    return


@app.cell
def _(WORKSPACE, aircraft, atm, np, sweep):
    import time as _time

    _t0 = _time.perf_counter()
    linear = aircraft.linear_model(atm, u_ref=float(np.sqrt(9 * 24)), avl_workspace=WORKSPACE / "linear")
    fast = linear.design_points(atm, sweep.u.to_numpy())
    fast_seconds = _time.perf_counter() - _t0
    return fast, fast_seconds, linear


@app.cell
def _(
    BLUE,
    ORANGE,
    fast,
    fast_seconds,
    go,
    linear,
    make_subplots,
    mo,
    np,
    style,
    sweep,
):
    _f = make_subplots(rows=1, cols=2, horizontal_spacing=0.1,
                       subplot_titles=("Strip cl is a straight line in C_L", "Fast model against the full sweep"))
    _wing = linear.strips.surface.str.startswith("mace0") & (linear.strips.Yle >= 0)
    _idx = np.flatnonzero(_wing.to_numpy())
    for _k, _i in enumerate(_idx[:: max(1, len(_idx) // 5)]):
        _f.add_trace(go.Scatter(x=linear.cl_nodes, y=linear.cl[:, _i], mode="lines+markers",
                                name=f"strip at y = {linear.strips.Yle[_i]:.2f} m", marker=dict(size=6)), 1, 1)
    _f.add_trace(go.Scatter(x=sweep.u, y=sweep.power, mode="lines+markers", name="full sweep (AVL every speed)",
                            line=dict(color=BLUE)), 1, 2)
    _f.add_trace(go.Scatter(x=fast.u, y=fast.power, mode="lines", name="fast linear model",
                            line=dict(color=ORANGE, dash="dash", width=3)), 1, 2)
    style(_f, None, None, None, height=420)
    _f.update_xaxes(title="Aircraft C_L (AVL node)", row=1, col=1)
    _f.update_yaxes(title="Strip cl", row=1, col=1)
    _f.update_xaxes(title="Airspeed (m/s)", row=1, col=2)
    _f.update_yaxes(title="Electrical power (W)", row=1, col=2)
    _m = sweep[["u", "power", "alpha"]].merge(fast[["u", "power", "alpha"]], on="u", suffixes=("_full", "_fast")).dropna()
    _dp = 100 * (_m.power_fast / _m.power_full - 1)
    mo.vstack([
        _f,
        mo.md(
            f"The fast model built and ran the {len(fast)} speeds in **{fast_seconds:.1f} s**. Against the full sweep, "
            f"power differs by {_dp.abs().max():.2f}% at most (mean {_dp.mean():+.2f}%), and α by up to "
            f"{(_m.alpha_fast - _m.alpha_full).abs().max():.1f}°."
        ),
    ])
    return


@app.cell(hide_code=True)
def _(aircraft, mo):
    _p = aircraft.propulsion
    mo.md(rf"""
    ## 9. Propulsion: from drag to electrical power

    In level flight thrust equals drag, $T = D = q S C_D$, shared between the {_p.n} props. The
    `PropulsionSystem` turns each prop's thrust into electrical power in two steps.

    **The prop: `MomentumPropeller` (the placeholder MACE0 uses).** The ideal actuator disk of area
    $A$ accelerates the air through it by the induced velocity $v_i$, from
    $T = 2\rho A v_i (V + v_i)$. The ideal power is $T(V + v_i)$, and real blades lose more to profile
    drag, swirl and tip losses, so the shaft power is

    $$P_\text{{shaft}} = \frac{{T\,(V + v_i)}}{{k}}, \qquad k = {_p.propeller.profile_efficiency[1]:.2f}\ ({_p.propeller.profile_efficiency[0]:.2f}\text{{–}}{_p.propeller.profile_efficiency[2]:.2f})$$

    $k$ was fitted to APC's published 12×6E, 16×10E and 21×13E tables (`docs/plans/propulsion-model.md`).
    Diameter counts through $v_i$: a heavily loaded small prop pays more. With the pitch given, the rpm
    is estimated from the blade angle at 75% radius. The model has no off-design loss, so it is
    optimistic for a prop far from its pitch.

    **The alternative: `TablePropeller`.** APC's thrust and power coefficients against advance ratio
    $J = V/(nD)$, one table per rpm, solved for the rpm that gives the thrust. At altitude it reads the
    table at the sea-level rpm with the same blade Re. Its likely end is APC's computed figure, and its
    low end divides by 0.85, because APC's tables are calculated, not measured.

    **The motor: `FactorMotor` (the placeholder).** Motor and ESC together as one efficiency,
    {_p.motor.factor:.2f} ({_p.motor.factor_range[0]:.2f}–{_p.motor.factor_range[2]:.2f}). **`DCMotor`** is the
    first-order model for when the motor is known: with $K_v$ in rad/s per volt,
    $I = I_0 + Q K_v$, $V = I R_m + \omega/K_v$ and $P_\text{{elec}} = VI/\eta_\text{{ESC}}$. It flags
    rpm the pack can't reach and current over the limit.

    **The power band.** `PropulsionSystem.power_band` takes the thrust at the ends of the drag range
    with the likely propulsion (`power_drag_low/high`), and the likely thrust with the propulsion at its
    ends (`power_prop_low/high`), and combines the two root-sum-square into `power_low/high`.
    """)
    return


@app.cell
def _(aircraft, atm, mo, point):
    _p = aircraft.propulsion
    _T = point["cd"] * 0.5 * atm.rho * point["u"] ** 2 * aircraft.S
    _t1 = _T / _p.n
    _vi = float(_p.propeller.induced_velocity(_t1, point["u"], atm.rho))
    _k = _p.propeller.profile_efficiency[1]
    _shaft = _t1 * (point["u"] + _vi) / _k
    _elec = _shaft / _p.motor.factor
    mo.md(
        f"""
    **At the worked point** ({point['u']:.0f} m/s): drag {_T:.2f} N, so each prop gives {_t1:.2f} N.

    | | Per prop | Both |
    |---|---|---|
    | Thrust power T V | {_t1 * point['u']:.1f} W | {_T * point['u']:.1f} W |
    | Induced velocity v_i | {_vi:.2f} m/s | |
    | Ideal power T (V + v_i) | {_t1 * (point['u'] + _vi):.1f} W | |
    | Shaft power, ÷ k = {_k:.2f} | {_shaft:.1f} W | {_shaft * _p.n:.1f} W |
    | Electrical power, ÷ {_p.motor.factor:.2f} | {_elec:.1f} W | **{_elec * _p.n:.1f} W** |

    Prop efficiency T V / P_shaft = {point['eta_prop']:.3f}, motor {point['eta_motor']:.2f}, overall
    **{point['eta_prop'] * point['eta_motor']:.3f}**, at an estimated {point['rpm']:,.0f} rpm. The library's
    figure is {point['power']:.1f} W, band {point['power_low']:.1f}–{point['power_high']:.1f} W (drag alone
    {point['power_drag_low']:.1f}–{point['power_drag_high']:.1f} W, propulsion alone
    {point['power_prop_low']:.1f}–{point['power_prop_high']:.1f} W).
        """
    )
    return


@app.cell
def _(
    BLUE,
    DCMotor,
    FactorMotor,
    GREEN,
    ORANGE,
    PropulsionSystem,
    TablePropeller,
    aircraft,
    atm,
    go,
    make_subplots,
    mo,
    pd,
    style,
    sweep,
):
    _s = sweep.dropna(subset=["cd"])
    _T = (_s.cd * 0.5 * atm.rho * _s.u**2 * aircraft.S).to_numpy()
    _mom = aircraft.propulsion.operate(atm, _s.u.to_numpy(), _T)
    _apc = PropulsionSystem(TablePropeller.load("12x6E"), FactorMotor(0.85), n=2)
    _tab = pd.concat([_apc.operate(atm, u, t) for u, t in zip(_s.u, _T)], ignore_index=True)
    # An illustrative DC motor, NOT MACE0's: the real motors are not known
    _dc = PropulsionSystem(TablePropeller.load("12x6E"), DCMotor(kv=900, rm=0.10, i0=0.8), n=2, voltage=14.8)
    _dct = pd.concat([_dc.operate(atm, u, t) for u, t in zip(_s.u, _T)], ignore_index=True)
    _f = make_subplots(rows=1, cols=2, horizontal_spacing=0.1,
                       subplot_titles=("Prop efficiency T·V / P_shaft", "Motor efficiency"))
    _f.add_trace(go.Scatter(x=_s.u, y=_mom.eta_prop, name="MomentumPropeller 12×6 (MACE0 placeholder)",
                            line=dict(color=BLUE)), 1, 1)
    _f.add_trace(go.Scatter(x=_s.u, y=_tab.eta_prop, name="APC 12×6E table", line=dict(color=ORANGE)), 1, 1)
    _f.add_trace(go.Scatter(x=_s.u, y=_mom.eta_motor, name="FactorMotor 0.85 (MACE0 placeholder)",
                            line=dict(color=BLUE)), 1, 2)
    _f.add_trace(go.Scatter(x=_s.u, y=_dct.eta_motor, name="DCMotor, illustrative Kv 900, Rm 0.10 Ω, I0 0.8 A, 4S",
                            line=dict(color=GREEN, dash="dash")), 1, 2)
    style(_f, None, None, None, height=420)
    _f.update_xaxes(title="Airspeed (m/s), level flight at sea level")
    _f.update_yaxes(range=[0, 1])
    mo.vstack([
        _f,
        mo.md(
            f"""
    Per-prop thrust in level flight is only {_T.min() / 2:.1f}–{_T.max() / 2:.1f} N. The momentum prop keeps
    a near-constant efficiency, about {_mom.eta_prop.mean():.2f}, because it assumes the prop is matched to every
    point. APC's 12×6E table at the same thrust gives {_tab.eta_prop.min():.2f}–{_tab.eta_prop.max():.2f}: a 12-inch
    prop is lightly loaded at these thrusts, and APC's blade-element figures charge more for that than the
    momentum model's fixed profile efficiency does. With the table prop the overall efficiency would be about
    {(_tab.eta_prop * 0.85).mean():.2f} rather than {(_mom.eta_prop * _mom.eta_motor).mean():.2f}.

    The dashed motor is **illustrative** (catalogue-class numbers, not MACE0's motor). Its efficiency falls as the
    shaft power falls, because the no-load current $I_0$ is a fixed loss; how far it falls depends on the real
    motor's Kv, Rm and I0. A fixed factor can't show this, and it matters for the MACE0 efficiency gap
    (comparison notebook).
            """
        ),
    ])
    return


@app.cell(hide_code=True)
def _(mace0, mo):
    _w = mace0.main_wing
    mo.md(rf"""
    ## 10. Solar power

    `SolarWing` places whole cells on the wing (the plot in step 1). MACE0 carries
    **{_w.npanels} cells**, each taken as **{_w.cell_power} W**, so **{_w.solar_power:.0f} W** in sun. That is a
    constant: it does not change with sun angle, time of day, latitude, cell temperature or the
    wing's curvature. The solar figure enters the mission in two places: the fastest speed the sun alone
    can hold, and how far it stretches the battery.
    """)
    return


@app.cell
def _(BLUE, band, go, mace0, np, style, sweep):
    _s = sweep.dropna(subset=["power"])
    _f = go.Figure()
    band(_f, _s.u, _s.power, _s.power_low, _s.power_high, BLUE, "Electrical power, level flight")
    _f.add_hline(y=mace0.main_wing.solar_power, line=dict(dash="dot"),
                 annotation_text=f"solar {mace0.main_wing.solar_power:.0f} W", annotation_position="top left")
    _cross = float(np.interp(mace0.main_wing.solar_power, _s.power, _s.u))
    _f.add_vline(x=_cross, line=dict(dash="dash", color="#999999"),
                 annotation_text=f"{_cross:.1f} m/s", annotation_position="bottom right")
    style(_f, "MACE0 power needed at sea level, against solar power", "Airspeed (m/s)", "Power (W)", height=420)
    _f
    return


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## 11. Mission numbers

    `assess_solar_performance` takes a sweep and turns it into mission figures (it was written for
    MACE2's mission: climb with no sun, then cruise at 20 and 30 m/s):

    - **Max solar speed**: where the power curve (a spline through the sweep) crosses the solar power.
    - **Climb**: `climb_height` in `climb_time` at the minimum-power speed, no sun. Thrust is the level
      drag plus the weight component, $T = D + m g\,\dot h / V$, through the same propulsion model.
      Capacity used = power × time / (cells × 4.0 V).
    - **Cruise capacity**: the battery down to 30% left, minus the climb.
    - **Endurance with no sun** at 20 and 30 m/s: cruise energy / power. **With sun** (30 m/s):
      cruise energy / (power − solar), unlimited when the sun covers it.

    It drops every sweep point that is outside the polar $c_l$ data **or has any strip below the
    polar Re**. On MACE0 that is every point, because the elliptical wing tips are below the
    lowest tripped SG6041 table at every speed (2–10% of the area). The cell below therefore
    **keeps the points with only that flag** and says so: the tips' profile drag comes from the lowest
    table, a small underestimate. That is a choice made here, not in the library.

    MACE0's battery is not recorded in the repo, so the pack below is a **placeholder**; change it.
    """)
    return


@app.cell
def _(mo):
    mission_inputs = mo.ui.dictionary({
        "cells": mo.ui.number(2, 12, value=4, label="Battery cells in series (placeholder)"),
        "capacity": mo.ui.number(1.0, 30.0, step=0.5, value=10.0, label="Battery capacity, Ah (placeholder)"),
        "climb_height": mo.ui.number(0, 3000, step=50, value=300, label="Climb height (m)"),
        "climb_time": mo.ui.number(1, 30, step=1, value=5, label="Climb time (min)"),
    })
    mission_inputs
    return (mission_inputs,)


@app.cell
def _(
    aircraft,
    assess_solar_performance,
    contextlib,
    io,
    mace0,
    mission_inputs,
    mo,
    pd,
    sweep,
):
    _v = mission_inputs.value
    # keep the points whose only flag is strips below the polar Re (see above)
    _tip_only = sweep.cl_in_range & sweep.re_below_range
    _kept = sweep.assign(valid=sweep.valid | _tip_only, re_below_range=sweep.re_below_range & ~_tip_only)
    _buf = io.StringIO()
    with contextlib.redirect_stdout(_buf):
        mission = assess_solar_performance(
            _kept, aircraft, mace0.main_wing.npanels, cell_power=mace0.main_wing.cell_power,
            battery_capacity=_v["capacity"], battery_cells=_v["cells"], altitude=0,
            climb_height=_v["climb_height"], climb_time=60 * _v["climb_time"],
        )
    _flat = {k: v for k, v in mission.items() if not isinstance(v, (dict, list))}
    for _k in ("endurance_no_sun", "endurance_sun"):
        for _u, _m in mission.get(_k, {}).items():
            _flat[f"{_k} at {_u} m/s (min)"] = _m
    mo.vstack([
        mo.md("What `assess_solar_performance` printed:"),
        mo.md("```\n" + _buf.getvalue() + "```"),
        mo.ui.table(pd.DataFrame({"figure": list(_flat), "value": [f"{v:.3g}" if isinstance(v, float) else str(v) for v in _flat.values()]}),
                    selection=None, show_column_summaries=False),
    ])
    return


@app.cell(hide_code=True)
def _(mo):
    mo.md(r"""
    ## What the prediction leaves uncertain

    - **Drag**: the low–high band is the root-sum-square of the surface-condition multipliers and the
      items' ranges. Induced drag is taken as exact, and there is no flight calibration.
    - **Below the polar data**: strips at the elliptical tips fly below the measured Re; points with a
      strip past its measured $c_l$ (here 9 m/s) have no drag at all rather than an extrapolated one.
    - **Propulsion** is a placeholder (momentum prop and a fixed motor factor) until the hardware is
      confirmed; its band is wide, and a real motor's part-load losses are not in it.
    - **Solar** is a constant 2.5 W per cell.
    - **The fast model** gives power within a fraction of a percent of the full sweep but α to about
      1.5°.

    The next two notebooks measure MACE0 in flight and put those measurements next to this prediction.
    """)
    return


if __name__ == "__main__":
    app.run()
