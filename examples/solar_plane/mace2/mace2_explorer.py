import marimo

__generated_with = "0.24.0"
app = marimo.App(width="medium", app_title="MACE2 explorer")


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
    import mace2_design as md

    logger.remove()
    logger.add(sys.stderr, level="WARNING")

    BLUE, GREY = "#1f6fb4", "#8c8c8c"
    OPTION_COLOURS = {"Option 1": "#e07b39", "Option 2": "#3a9d5d", "Option 3": "#9b59b6"}
    return BLUE, GREY, OPTION_COLOURS, go, make_subplots, md, mo, np, pd, replace


@app.cell
def _(mo):
    mo.md(r"""
    # MACE2 explorer

    Change the design on the left of each tab and the numbers below follow. Start from one of the three design options, then move the sliders.

    - Tabs marked **⟳** change the geometry, mass or sweep. With the **fast model** (the default) that is one coarse AVL run and about a second per change; power is within about 0.5% of the full sweep (`docs/plans/fast-performance.md`). Switch to the **full AVL sweep** to check a design against the numbers in the summary: about a minute for 22 speeds on 16 cores, cached for each geometry.
    - The other tabs (propulsion, battery and mission) only change how the sweep is used, so they update at once.
    - The three options are compared through the same model as this design, so a difference comes from the design, not the model.

    Drag is the itemised build-up of `mace2_drag.py` with tripped polars on the cell-covered surfaces, as in `aircraft_performance_summary.md`. Shaded bands are the low-high drag range.
    """)
    return


@app.cell
def _(md, mo):
    preset = mo.ui.dropdown(list(md.OPTIONS), value="Option 1", label="Start from")
    return (preset,)


@app.cell
def _(md, mo, preset):
    _d0 = md.OPTIONS[preset.value]

    def _s(field, start, stop, step, label):
        return mo.ui.slider(
            start, stop, step=step, value=getattr(_d0, field), label=label,
            show_value=True, full_width=True,
        )

    controls = mo.ui.dictionary(
        {
            "nrows_inner": _s("nrows_inner", 6, 32, 1, "Inner panel: cell rows (span, both sides)"),
            "nrows_outer": _s("nrows_outer", 6, 32, 1, "Outer panel: cell rows (span, both sides)"),
            "ncols_root": _s("ncols_root", 1, 5, 1, "Root: cell columns (chord)"),
            "ncols_tip": _s("ncols_tip", 1, 5, 1, "Tip: cell columns (chord)"),
            "flap_w": _s("flap_w", 0.0, 0.2, 0.01, "Flap chord (m)"),
            "aileron_w": _s("aileron_w", 0.0, 0.2, 0.01, "Aileron chord (m)"),
            "hstab_nrows": _s("hstab_nrows", 4, 14, 1, "Tailplane: cell rows"),
            "hstab_ncols": _s("hstab_ncols", 1, 3, 1, "Tailplane: cell columns"),
            "elevator_w": _s("elevator_w", 0.04, 0.15, 0.01, "Elevator chord (m)"),
            "tail_arm": _s("tail_arm", 1.2, 3.0, 0.05, "Tail arm and boom length (m)"),
            "fin_height": _s("fin_height", 0.2, 0.7, 0.05, "Fin height (m)"),
            "fin_chord": _s("fin_chord", 0.1, 0.4, 0.05, "Fin chord (m)"),
            "pod_length": _s("pod_length", 0.6, 1.6, 0.05, "Pod length (m)"),
            "pod_diameter": _s("pod_diameter", 0.08, 0.25, 0.01, "Pod diameter (m)"),
            "boom_diameter": _s("boom_diameter", 0.02, 0.12, 0.005, "Boom diameter (m)"),
            "mass": _s("mass", 5.0, 16.0, 0.1, "Mass (kg)"),
            "altitude": _s("altitude", 0.0, 9000.0, 500.0, "Altitude (m)"),
            "u_min": _s("u_min", 7.0, 14.0, 1.0, "Sweep from (m/s)"),
            "u_max": _s("u_max", 20.0, 35.0, 1.0, "Sweep to (m/s)"),
            "u_step": _s("u_step", 0.5, 3.0, 0.5, "Sweep step (m/s)"),
            "prop_diameter_in": _s("prop_diameter_in", 10.0, 26.0, 1.0, "Propeller diameter (in)"),
            "prop_pitch_in": _s("prop_pitch_in", 6.0, 16.0, 1.0, "Propeller pitch (in)"),
            "prop_profile_efficiency": _s("prop_profile_efficiency", 0.6, 0.9, 0.01, "Prop profile efficiency (momentum model)"),
            "motor_efficiency": _s("motor_efficiency", 0.6, 0.95, 0.01, "Motor efficiency"),
            "battery_cells": _s("battery_cells", 3, 14, 1, "Battery cells in series"),
            "battery_capacity": _s("battery_capacity", 5.0, 30.0, 0.1, "Battery capacity (Ah)"),
            "cell_power": _s("cell_power", 1.5, 3.5, 0.1, "Power per solar cell (W)"),
            "climb_height": _s("climb_height", 500.0, 4000.0, 100.0, "Climb height (m)"),
            "climb_time_min": _s("climb_time_min", 5.0, 30.0, 1.0, "Climb time (min)"),
        }
    )
    _groups = {
        "Wing ⟳": ["nrows_inner", "nrows_outer", "ncols_root", "ncols_tip", "flap_w", "aileron_w"],
        "Tail & body ⟳": ["hstab_nrows", "hstab_ncols", "elevator_w", "tail_arm", "fin_height", "fin_chord", "pod_length", "pod_diameter", "boom_diameter"],
        "Mass & sweep ⟳": ["mass", "altitude", "u_min", "u_max", "u_step"],
        "Propulsion": ["prop_diameter_in", "prop_pitch_in", "prop_profile_efficiency", "motor_efficiency"],
        "Battery & mission": ["battery_cells", "battery_capacity", "cell_power", "climb_height", "climb_time_min"],
    }
    control_panel = mo.ui.tabs({k: mo.vstack([controls[f] for f in v]) for k, v in _groups.items()})
    return control_panel, controls


@app.cell
def _(md, preset, controls, replace):
    _d0 = md.OPTIONS[preset.value]
    design = replace(_d0, **{k: type(getattr(_d0, k))(v) for k, v in controls.value.items()})
    craft = md.build(design)
    geo = craft.geometry()
    base_geo = md.build(_d0).geometry()
    return base_geo, craft, design, geo


@app.cell
def _(BLUE, craft, md):
    planform = md.planform(craft, BLUE)
    return (planform,)


@app.cell
def _(base_geo, geo, mo, np, preset):
    def _stat(key, label, fmt, unit="", better="increase"):
        v, b = geo[key], base_geo[key]
        same = np.isclose(v, b)
        return mo.stat(
            f"{v:{fmt}}{unit}",
            label=label,
            caption="as " + preset.value if same else f"{preset.value}: {b:{fmt}}{unit}",
            direction=None if same else ("increase" if v > b else "decrease"),
            target_direction=better,
            bordered=True,
        )

    _cards = [
        _stat("span", "Span", ".2f", " m"),
        _stat("area", "Wing area", ".2f", " m²"),
        _stat("aspect_ratio", "Aspect ratio", ".1f"),
        _stat("npanels", "Solar cells", ".0f"),
        _stat("solar_power", "Solar power", ".0f", " W"),
        _stat("wing_loading", "Wing loading", ".2f", " kg/m²", "decrease"),
        _stat("tail_volume", "Tail volume", ".2f"),
        _stat("landing_speed", "Landing, 4000 m CL 0.7", ".1f", " m/s", "decrease"),
    ]
    # two cards a row, beside the controls
    geometry_stats = mo.vstack(
        [mo.hstack(_cards[i : i + 2], widths="equal") for i in range(0, len(_cards), 2)]
    )
    return (geometry_stats,)


@app.cell
def _(control_panel, geometry_stats, mo, planform, preset):
    mo.vstack(
        [
            mo.md("## Design"),
            preset,
            mo.hstack([control_panel, geometry_stats], widths=[1.4, 1], align="start", gap=2),
            planform,
        ]
    )
    return


@app.cell
def _(mo):
    FAST, FULL = "Fast model (about 1 s)", "Full AVL sweep"
    model = mo.ui.radio([FAST, FULL], value=FAST, label="Performance from", inline=True)
    run = mo.ui.run_button(label="Run AVL sweep", kind="success")
    return FULL, model, run


@app.cell
def _(FULL, craft, design, md, mo, model, os_cpus, pd, run):
    # fast model by default; the full sweep is the committed one for an unchanged
    # option, otherwise the cache, otherwise AVL when the button is pressed
    _n = len(md.speeds(design))
    sweep_button = None
    if model.value != FULL:
        sweep_df = md.fast_sweep(craft)
        sweep_note = (
            "**Fast model**: one coarse AVL run, then every speed from the linear model; "
            "power within about 0.5% of the full sweep, alpha within about 1.5°, and points "
            "at the stall edge may be dropped (docs/plans/fast-performance.md)."
        )
    else:
        _match = next((k for k, o in md.OPTIONS.items() if o.aero_key() == design.aero_key()), None)
        if _match is not None:
            sweep_df = pd.read_csv(md.OPTION_SWEEPS[_match])
            sweep_note = f"**Full AVL sweep**: aerodynamics as {_match}, using its committed sweep, `{md.OPTION_SWEEPS[_match].name}`."
        else:
            sweep_df = md.cached_sweep(craft)
            sweep_note = "**Full AVL sweep**: using the cached sweep for this geometry."
            if sweep_df is None and not run.value:
                sweep_df = md.fast_sweep(craft)
                sweep_note = (
                    "**No full sweep for this geometry yet; showing the fast model.** "
                    f"The full sweep, {_n} speeds, takes about {max(10, round(_n * 50 / os_cpus))} s "
                    f"on {os_cpus} cores."
                )
                sweep_button = run
            elif sweep_df is None:
                with mo.status.progress_bar(
                    total=_n, title="Running AVL", subtitle=f"{_n} speeds, {os_cpus} at a time", remove_on_exit=True
                ) as _bar:
                    sweep_df = md.sweep(craft, progress=_bar.update)
                sweep_note = "**Full AVL sweep**: ran a new one; it is cached for next time."
    return sweep_button, sweep_df, sweep_note


@app.cell
def _():
    import os

    os_cpus = os.cpu_count() or 1
    return (os_cpus,)


@app.cell
def _(craft, md, sweep_df):
    result = md.mission(craft, sweep_df)
    powered = md.with_power(craft, sweep_df)
    return powered, result


@app.cell
def _(FULL, md, model, pd):
    # the three options for comparison, through the same model as this design:
    # the fast model, or the committed full sweeps
    baselines = {}
    for _name, _opt in md.OPTIONS.items():
        _bm = md.build(_opt)
        _sw = pd.read_csv(md.OPTION_SWEEPS[_name]) if model.value == FULL else md.fast_sweep(_bm)
        baselines[_name] = dict(craft=_bm, sweep=md.with_power(_bm, _sw), mission=md.mission(_bm, _sw))
    return (baselines,)


@app.function
def metric(mission: dict, key: str, sub=None):
    """A mission number, or None when the sweep could not give it."""
    v = mission.get(key)
    if isinstance(v, dict):
        v = v.get(sub)
    return None if v is None else float(v)


@app.cell
def _():
    # (label, key, sub, format, unit, better)
    METRICS = [
        ("Max solar speed", "max_solar_speed", None, ".2f", " m/s", "increase"),
        ("Climb speed (min. power)", "climb_speed", None, ".0f", " m/s", None),
        ("Climb power", "climb_power", None, ".0f", " W", "decrease"),
        ("Climb capacity", "climb_capacity", None, ".2f", " Ah", "decrease"),
        ("Cruise capacity to 30%", "cruise_capacity", None, ".2f", " Ah", "increase"),
        ("No-sun endurance, 20 m/s", "endurance_no_sun", 20, ".0f", " min", "increase"),
        ("No-sun endurance, 30 m/s", "endurance_no_sun", 30, ".0f", " min", "increase"),
        ("Solar endurance, 30 m/s", "endurance_sun", 30, ".0f", " min", "increase"),
    ]
    return (METRICS,)


@app.cell
def _(METRICS, baselines, mo, model, preset, result, sweep_button, sweep_note):
    def _range(key, sub, fmt):
        lo, hi = metric(result["low"], key, sub), metric(result["high"], key, sub)
        if lo is None or hi is None:
            return ""
        lo, hi = sorted((lo, hi))
        return f"range {lo:{fmt}}–{hi:{fmt}}"

    def _card(label, key, sub, fmt, unit, better):
        v = metric(result["likely"], key, sub)
        b = metric(baselines[preset.value]["mission"]["likely"], key, sub)
        if v is None:
            return mo.stat("—", label=label, caption="not reached in the sweep", bordered=True)
        same = b is not None and abs(v - b) < 10 ** -int(fmt[1]) / 2
        caption = _range(key, sub, fmt)
        if b is not None and not same:
            caption += f" · {preset.value} {b:{fmt}}"
        return mo.stat(
            f"{v:{fmt}}{unit}",
            label=label,
            caption=caption,
            direction=None if (same or b is None or better is None) else ("increase" if v > b else "decrease"),
            target_direction=better or "increase",
            bordered=True,
        )

    mo.vstack(
        [
            mo.md("## Performance"),
            model,
            mo.md(f"<small>{sweep_note}</small>"),
            *([sweep_button] if sweep_button is not None else []),
            mo.hstack([_card(*m) for m in METRICS], wrap=True, widths="equal"),
        ]
    )
    return


@app.cell
def _(BLUE, GREY, OPTION_COLOURS, baselines, craft, design, go, make_subplots, np, powered):
    def _power_figure():
        p = powered
        fig = make_subplots(
            rows=2, cols=1, shared_xaxes=True, row_heights=[0.72, 0.28], vertical_spacing=0.06,
        )
        for name, b in baselines.items():
            s = b["sweep"]
            fig.add_trace(
                go.Scatter(x=s.u, y=s.power, name=name, mode="lines",
                           line=dict(color=OPTION_COLOURS[name], width=1.5, dash="dot")),
                row=1, col=1,
            )
        fig.add_trace(go.Scatter(x=p.u, y=p.power_high, line=dict(width=0), hoverinfo="skip", showlegend=False), row=1, col=1)
        fig.add_trace(
            go.Scatter(x=p.u, y=p.power_low, fill="tonexty", fillcolor="rgba(31,111,180,0.18)",
                       line=dict(width=0), name="Drag range", hoverinfo="skip"),
            row=1, col=1,
        )
        fig.add_trace(
            go.Scatter(x=p.u, y=p.power, name="This design", mode="lines+markers",
                       line=dict(color=BLUE, width=3), marker=dict(size=5)),
            row=1, col=1,
        )
        fig.add_hline(y=craft.solar_power, line=dict(color="#d4a017", dash="dash"), row=1, col=1,
                      annotation_text=f"solar {craft.solar_power:.0f} W", annotation_position="top left")
        # speeds without a valid profile-drag prediction
        bad = p.loc[~p.cl_in_range.astype(bool) | p.re_below_range.astype(bool)]
        for u in bad.u:
            fig.add_vrect(x0=u - design.u_step / 2, x1=u + design.u_step / 2, fillcolor=GREY, opacity=0.15,
                          line_width=0, row="all", col=1)
        fig.add_trace(
            go.Scatter(x=p.u, y=p.max_cl_clmax, name="max strip cl / clmax", mode="lines+markers",
                       line=dict(color="#c0392b", width=2), marker=dict(size=4), showlegend=False),
            row=2, col=1,
        )
        fig.add_hline(y=1.0, line=dict(color="#c0392b", dash="dash", width=1), row=2, col=1)
        ymax = np.nanmax([np.nanmax(p.power_high), *(np.nanmax(b["sweep"].power) for b in baselines.values())])
        fig.update_yaxes(title_text="Electrical power (W)", range=[0, min(ymax * 1.05, 3 * craft.solar_power + 400)], row=1, col=1)
        fig.update_yaxes(title_text="cl / clmax", range=[0, max(1.2, float(np.nanmax(p.max_cl_clmax)) * 1.05)], row=2, col=1)
        fig.update_xaxes(title_text="Airspeed (m/s)", row=2, col=1)
        fig.update_layout(
            template="plotly_white", height=580, hovermode="x unified",
            margin=dict(l=10, r=10, t=90, b=10),
            title=dict(text=f"Power for level flight at {design.altitude:.0f} m (grey: outside the polar data)", font=dict(size=15), y=0.97),
            legend=dict(orientation="h", yanchor="bottom", y=1.03, x=0),
        )
        return fig

    power_figure = _power_figure()
    power_figure
    return


@app.cell
def _(craft, go, np, powered):
    def _drag_figure():
        # speeds with a profile-drag prediction only
        p = powered.loc[powered.profile_cd.notna()]
        q_s = 0.5 * craft.atm.rho * p.u**2 * craft.aircraft.S
        parts = {
            "Induced": "induced_cd",
            "Profile, tripped (cells)": "profile_cd_tripped",
            "Profile, clean (fins)": "profile_cd_clean",
        }
        parts |= {
            c.removeprefix("cd_").replace("_", " ").capitalize(): c
            for c in p.columns
            if c.startswith("cd_") and c not in ("cd_low", "cd_high")
        }
        parts["Flight calibration"] = "calibration_cd"
        fig = go.Figure()
        for label, col in parts.items():
            if col in p and np.nanmax(np.abs(p[col])) > 0:
                fig.add_trace(go.Scatter(x=p.u, y=q_s * p[col], name=label, stackgroup="drag", mode="lines", line=dict(width=0.5)))
        fig.update_layout(
            template="plotly_white", height=420, hovermode="x unified",
            title=dict(text="Where the drag comes from (speeds inside the polar data)", font=dict(size=15)),
            xaxis_title="Airspeed (m/s)", yaxis_title="Drag (N)",
            margin=dict(l=10, r=10, t=40, b=10),
        )
        return fig

    drag_figure = _drag_figure()
    drag_figure
    return


@app.cell
def _(METRICS, baselines, mo, pd, result):
    def _fmt(m, key, sub, fmt, unit):
        v = metric(m["likely"], key, sub)
        if v is None:
            return "—"
        lo, hi = metric(m["low"], key, sub), metric(m["high"], key, sub)
        rng = "" if lo is None or hi is None else f" ({min(lo, hi):{fmt}}–{max(lo, hi):{fmt}})"
        return f"{v:{fmt}}{unit}{rng}"

    _cols = {"This design": result} | {k: b["mission"] for k, b in baselines.items()}
    comparison = pd.DataFrame(
        {name: [_fmt(m, key, sub, fmt, unit) for _, key, sub, fmt, unit, _ in METRICS] for name, m in _cols.items()},
        index=[label for label, *_ in METRICS],
    ).rename_axis("Mission").reset_index()
    mo.vstack([mo.md("### Compared with the design options"), mo.ui.table(comparison, selection=None, pagination=False, show_download=False, show_column_summaries=False, show_data_types=False)])
    return


@app.cell
def _(mo, powered, result):
    _cols = ["u", "cl", "alpha", "cd", "cd_low", "cd_high", "profile_cd", "induced_cd", "parasite_cd",
             "power", "power_low", "power_high", "max_cl_clmax", "valid", "cl_in_range", "re_in_range"]
    mo.accordion(
        {
            "Mission log (assess_solar_performance)": mo.md(f"```text\n{result['log']}\n```"),
            "Sweep data": mo.ui.table(powered[_cols].round(5), selection=None, pagination=False, show_download=True),
            "Assumptions": mo.md(
                """
- The fast model trims AVL once (6x8 vortices per surface, five CLs from 0 to 1.6, lift slopes at the geometric mean of the sweep's speeds) and interpolates the strip loads in CL; the full sweep runs AVL at every speed with 12x20 vortices. The summary uses the full sweep.
- Cells are 130 mm square; the wing and tailplane are covered, so their profile drag uses the tripped polars (SG6041T, SD8020T2). The fins use the clean SD8020.
- Profile drag interpolates the UIUC tables (no extrapolation). Speeds where a strip's cl is above the data, or its Re below it, have no drag prediction and are left out of the mission numbers (grey in the chart). Re above the data uses the highest-Re table.
- Mass is a point mass you set: it does not follow the span or battery. Drag items scale with the pod, booms, junctions and control surfaces as in `mace2_drag.py`.
- Propulsion is a fixed efficiency propeller times a fixed efficiency motor. The climb is at the minimum-power speed of the sweep, with no sun. Endurance uses the battery down to 30%, at 4.0 V per cell.
                """
            ),
        }
    )
    return


if __name__ == "__main__":
    app.run()
