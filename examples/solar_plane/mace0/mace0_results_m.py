import marimo

__generated_with = "0.24.2"
app = marimo.App(width="medium")


@app.cell
def _():
    import marimo as mo
    import pandas as pd
    import plotly.graph_objects as go

    return go, mo, pd


@app.cell
def _(mo, pd):
    # Sweeps written by mace0.py. cd and power are the likely values, *_low and
    # *_high the range from the drag items' and surface conditions' uncertainties.
    results_sl = pd.read_csv(mo.notebook_dir() / "airspeed_sweep_sl.csv")
    results_9000 = pd.read_csv(mo.notebook_dir() / "airspeed_sweep_9000.csv")
    return results_9000, results_sl


@app.cell
def _(go):
    COLOURS = {"Sea Level": "#257de0", "9000 m": "#f47230"}

    def add_band(fig, x, likely, low, high, name):
        """A likely line with a shaded low-high band behind it."""
        colour = COLOURS[name]
        fill = "rgba({},{},{},0.18)".format(*(int(colour[i : i + 2], 16) for i in (1, 3, 5)))
        fig.add_trace(go.Scatter(x=x, y=high, mode="lines", line=dict(width=0), showlegend=False,
                                 legendgroup=name, hoverinfo="skip"))
        fig.add_trace(go.Scatter(x=x, y=low, mode="lines", line=dict(width=0), fill="tonexty",
                                 fillcolor=fill, legendgroup=name, name=f"{name}, low-high",
                                 hoverinfo="skip"))
        fig.add_trace(go.Scatter(x=x, y=likely, mode="lines+markers", line=dict(color=colour),
                                 legendgroup=name, name=f"{name}, likely"))
        return fig

    return (add_band,)


@app.cell
def _(results_sl):
    results_sl
    return


@app.cell
def _(add_band, go, results_9000, results_sl):
    # L/D vs Airspeed plot: high drag gives the low L/D
    fig_ld = go.Figure()
    for _name, _r in (("Sea Level", results_sl), ("9000 m", results_9000)):
        add_band(fig_ld, _r.u, _r.cl / _r.cd, _r.cl / _r.cd_high, _r.cl / _r.cd_low, _name)
    fig_ld.update_layout(
        template="plotly_white",
        title="MACE0 L/D vs Airspeed",
        xaxis_title="Airspeed (m/s)",
        yaxis_title="L/D",
    )
    fig_ld
    return


@app.cell
def _(add_band, go, mo, results_9000, results_sl):
    import sys
    from acdesign.atmosphere import Atmosphere

    # Import main_wing and aircraft from mace0 module
    sys.path.insert(0, str(mo.notebook_dir()))
    from mace0 import main_wing, aircraft

    # Calculate airspeed for Cl = 0.6 at both altitudes
    # L = 0.5 * rho * V^2 * S * Cl, where L = m * g
    # V = sqrt(2 * m * g / (rho * S * Cl))
    target_cl = 0.7
    g = 9.81

    atm_sl = Atmosphere.alt(0)
    atm_9000 = Atmosphere.alt(9000)

    # V = sqrt(2 * L / (rho * S * Cl)) = sqrt(2 * m * g / (rho * S * Cl))
    u_sl_cl06 = (2 * aircraft.mass.m[0] * g / (atm_sl.rho * aircraft.S * target_cl)) ** 0.5
    u_9000_cl06 = (2 * aircraft.mass.m[0] * g / (atm_9000.rho * aircraft.S * target_cl)) ** 0.5

    fig_power = go.Figure()
    for _name, _r in (("Sea Level", results_sl), ("9000 m", results_9000)):
        add_band(fig_power, _r.u, _r.power, _r.power_low, _r.power_high, _name)
    fig_power.add_hline(
        y=main_wing.npanels * main_wing.cell_power,
        line_dash="dot",
        annotation_text="Available Solar Power",
        annotation_position="top left",
    )
    fig_power.add_vline(
        x=u_sl_cl06,
        line_dash="dash",
        line_color="blue",
        annotation=dict(
            text=f"SL Cl={target_cl:.2f} ({u_sl_cl06:.1f} m/s)",
            textangle=90
        )
    
    )
    fig_power.add_vline(
        x=u_9000_cl06,
        line_dash="dash",
        line_color="orange",
        annotation=dict(
            text=f"9000m Cl={target_cl:.2f} ({u_9000_cl06:.1f} m/s)",
            textangle=90
        )
    )
    fig_power.update_layout(
        template="plotly_white",
        title="MACE0 Power vs Airspeed",
        xaxis=dict(
            range=[8, 25],
            title="Airspeed (m/s)",
        ),
        yaxis=dict(
            range=[0, 250],
            title="Power (W)",
        ),
    )
    fig_power
    return


if __name__ == "__main__":
    app.run()
