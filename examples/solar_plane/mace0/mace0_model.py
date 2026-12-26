"""MACE0's performance model, from prediction and from its flight logs.

Makes three models (acdesign.performance.model.PerformanceModel):

- predicted: from the committed airspeed sweeps (mace0.py; no AVL run here),
  saved to mace0_predicted.json next to this script;
- flight: polar fitted to the glides of FOLDED_GLIDE_LOGS (the only flight
  with the props folded in the glides) and propulsion to the powered windows
  of the logs in FIT_LOGS;
- hybrid: the predicted polar with the propulsion fitted to the same powered
  windows.

The flight and hybrid models are also fitted with PitchPropulsion (named
"flight-pitch" and "hybrid-pitch", compared but not saved), which keeps the
drag of the lightly loaded props apart from the motor's losses. Whether they
match CHECK_LOGS, at a lower density, better than the momentum fits is the test
of docs/plans/mace0-performance-gap.md.

The flight and hybrid models are saved to flight_test_data/ next to this script
(not in the repository: the logs are work data). Each model is then compared
with the fitted logs and with CHECK_LOGS, which take no part in the fit.

The logs are read from MACE0_LOGS (set it in .env). The airspeed scale of each
log is fitted from the wind triangle first.

    python examples/solar_plane/mace0/mace0_model.py
"""

import os
from pathlib import Path

import numpy as np
import pandas as pd
from mace0 import aircraft, main_wing, sweeps

from acdesign.atmosphere import Atmosphere
import acdesign.environment  # noqa: F401  (loads .env, for MACE0_LOGS)
from acdesign.flightlog import FlightLog, LogSetup, airspeed_calibration, flight_state, steady_windows
from acdesign.performance.fit import binned, compare, model_from_flight, model_from_prediction
from acdesign.performance.model import ENDS, PerformanceModel
from acdesign.performance.propeller import INCH
from acdesign.performance.solar import SolarArray
from acdesign.solar_wing import pw

HERE = Path(__file__).parent
LOGS = Path(os.environ.get("MACE0_LOGS", HERE / "flight_test_data" / "logs"))
OUT = HERE / "flight_test_data"
SETUP = LogSetup(propulsion_batteries=(0, 1), solar_batteries=(2, 3))
FIT_LOGS = ["mace_02_glides.bin", "mace_02_glides_crash.bin", "mace_02_thrust.bin"]
CHECK_LOGS = ["kenya_1.BIN"]
# The props folded in the glides only on the last glide flight (September, ESC brake set). On every
# other flight they freewheeled, which adds about 0.006-0.007 to CD (docs/mace0_flight_test_review.md),
# so only these glides describe the airframe's polar.
FOLDED_GLIDE_LOGS = ["mace_02_glides_crash.bin"]
# Two 12x6 props, as in mace0.py; not confirmed (docs/tasks/propulsion-hardware.md)
N_PROPS, DIAMETER, PITCH = 2, 12 * INCH, 6 * INCH


# Solar cells: SolarWing.cell_power (2.5 W per 0.13 m cell at 1000 W/m^2) is the
# likely efficiency, with +-10% ends assumed: the cells have not been measured.
SOLAR_EFFICIENCY = main_wing.cell_power / (1000 * pw**2)
SOLAR = SolarArray.from_solar_wing(
    main_wing,
    {"low": 1.1 * SOLAR_EFFICIENCY, "likely": SOLAR_EFFICIENCY, "high": 0.9 * SOLAR_EFFICIENCY},
    source="SolarWing.cell_power 2.5 W per cell at 1000 W/m^2 (cells, curvature, MPPT and wiring together); "
    "+-10% assumed, not measured",
)


def predicted_model() -> PerformanceModel:
    sw = [(Atmosphere.alt(alt), pd.read_csv(HERE / f"airspeed_sweep_{name}.csv")) for name, (alt, *_) in sweeps.items()]
    model = model_from_prediction(
        aircraft,
        sw,
        source="mace0.py airspeed sweeps (airspeed_sweep_*.csv); propulsion is the placeholder 12x6 momentum "
        "model with a 0.80-0.88 motor factor; no electronics power",
    )
    model.solar = SOLAR
    return model


def log_windows(name: str) -> tuple[pd.DataFrame, pd.DataFrame, dict]:
    """The log's glide and powered windows with its airspeed scale applied, and
    its calibration (warnings logged when it trips the airspeed checks)."""
    log = FlightLog.read(LOGS / name)
    state = flight_state(log, SETUP)
    straight = ((state.tas > 8) & (state.roll.abs() < np.radians(20))).to_numpy()
    cal = airspeed_calibration(state, straight, log=name)
    state = flight_state(log, LogSetup(SETUP.propulsion_batteries, SETUP.solar_batteries, cal.scale))
    info = dict(log=name, airspeed_scale=cal.scale, wind_triangle_rms=cal.rms, max_power=state.power_prop.max(),
                warnings=len(cal.warnings), calibration=cal)  # fmt: skip
    return steady_windows(state, "glide").assign(log=name), steady_windows(state, "powered").assign(log=name), info


def describe(model: PerformanceModel) -> str:
    lines = [f"{model.name}: mass {model.mass} kg, S {model.S:.3f} m^2, chord {model.chord:.3f} m, CLmax {model.cl_max:.2f}"]
    for end in ENDS:
        pol, prop = model.polars[end], model.propulsion[end]
        p = f"CD0 {pol.cd0:.4f}, k {pol.k:.4f}" if hasattr(pol, "cd0") else "table polar"
        q = f"efficiency {prop.efficiency:.3f}, idle {prop.idle_power:.0f} W" if hasattr(prop, "efficiency") else "table propulsion"
        lines.append(f"  {end:6s} {p}; {q}; motor off {prop.off_power:.0f} W")
    return "\n".join(lines)


def main():
    pd.set_option("display.width", 200)
    predicted = predicted_model()
    predicted.save(HERE / "mace0_predicted.json")
    print(describe(predicted))
    missing = [n for n in FIT_LOGS + CHECK_LOGS if not (LOGS / n).exists()]
    if missing:
        print(f"\nLogs not found in {LOGS}: {', '.join(missing)}; set MACE0_LOGS. Stopping after the predicted model.")
        return

    wins = {n: log_windows(n) for n in FIT_LOGS + CHECK_LOGS}
    info = pd.DataFrame([w[2] for w in wins.values()]).drop(columns="calibration")
    print("\n" + info.round(3).to_string(index=False))
    calibrations = [wins[n][2]["calibration"] for n in FIT_LOGS]
    glides = pd.concat([wins[n][0] for n in FIT_LOGS], ignore_index=True)
    folded = glides[glides.log.isin(FOLDED_GLIDE_LOGS)]
    freewheeling = glides[~glides.log.isin(FOLDED_GLIDE_LOGS)]
    powered = pd.concat([wins[n][1] for n in FIT_LOGS], ignore_index=True)
    max_power = max(wins[n][2]["max_power"] for n in FIT_LOGS)
    common = dict(
        name="MACE0 flight",
        mass=predicted.mass,
        S=predicted.S,
        chord=predicted.chord,
        cl_max=predicted.cl_max,
        n_props=N_PROPS,
        diameter=DIAMETER,
        max_power=max_power,
        airspeed_calibration=calibrations,
        # electronics with the motor off: every glide, whatever the props did
        off_power=float(glides.power_prop.median()),
    )
    flight = model_from_flight(
        folded,
        powered,
        **common,
        source=f"polar fitted to the folded-prop glides of {', '.join(FOLDED_GLIDE_LOGS)}; propulsion to the "
        f"powered windows of {', '.join(FIT_LOGS)}; CLmax from the prediction",
    )
    hybrid = model_from_flight(
        glides,
        powered,
        **{**common, "name": "MACE0 hybrid"},
        polars=predicted.polars,
        source=f"predicted polar; propulsion fitted to {', '.join(FIT_LOGS)}",
    )
    pitch = dict(propulsion_kind="pitch", pitch=PITCH)
    flight_pitch = model_from_flight(folded, powered, **{**common, "name": "MACE0 flight-pitch"}, **pitch)
    hybrid_pitch = model_from_flight(glides, powered, **{**common, "name": "MACE0 hybrid-pitch"}, polars=predicted.polars, **pitch)
    flight.solar = hybrid.solar = SOLAR
    OUT.mkdir(exist_ok=True)
    flight.save(OUT / "mace0_flight.json")
    hybrid.save(OUT / "mace0_hybrid.json")
    print(f"\n{describe(flight)}\n{describe(hybrid)}\n{describe(flight_pitch)}\n{describe(hybrid_pitch)}")
    print("\nAirspeed calibration warnings (also saved in the flight and hybrid models' source)")
    for w in flight.source["airspeed_calibration"]["warnings"] + wins[CHECK_LOGS[0]][2]["calibration"].warnings:
        print(f"  {w}")

    check_g = pd.concat([wins[n][0] for n in CHECK_LOGS], ignore_index=True)
    check_p = pd.concat([wins[n][1] for n in CHECK_LOGS], ignore_index=True)
    rows = []
    for model in (predicted, flight, hybrid, flight_pitch, hybrid_pitch):
        for label, w in (("folded glides", folded), ("freewheeling glides", freewheeling), ("fit powered", powered),
                         ("check glides", check_g), ("check powered", check_p)):  # fmt: skip
            if len(w) == 0:
                continue
            c = compare(model, w, predicted.mass)
            b = binned(c)
            rows.append(
                dict(
                    model=model.name,
                    windows=label,
                    n=len(c),
                    measured_over_likely=c.measured.sum() / c.likely.sum(),
                    median_ratio=c.ratio.median(),
                    bins_in_band=f"{b.inside.sum()}/{len(b)}",
                )
            )
    print("\nMeasured against model (CD for glides, battery power for powered windows)")
    print(pd.DataFrame(rows).round(3).to_string(index=False))

    for model in (predicted, flight):
        c = compare(model, freewheeling, predicted.mass)
        print(f"\nFreewheeling props over {model.name}'s polar: CD {np.median(c.measured - c.likely):+.4f} "
              f"(median over {len(c)} windows; quartiles {np.percentile(c.measured - c.likely, 25):+.4f} to "
              f"{np.percentile(c.measured - c.likely, 75):+.4f})")  # fmt: skip

    print("\nBinned by airspeed, flight model")
    for w in (folded, freewheeling, powered, check_p):
        print(binned(compare(flight, w, predicted.mass)).round(3).to_string(index=False))
    print("\nPowered windows binned by airspeed, flight-pitch model")
    for w in (powered, check_p):
        print(binned(compare(flight_pitch, w, predicted.mass)).round(3).to_string(index=False))

    V = np.arange(9, 25, 1.0)
    level = pd.DataFrame({"V": V})
    for model in (predicted, flight, hybrid, flight_pitch, hybrid_pitch):
        for end in ENDS:
            level[f"{model.name.split()[-1]}_{end}"] = model.operate(V, Atmosphere.alt(0).rho, end=end)["power"]
    print("\nLevel flight battery power at sea level (W)")
    print(level.round(0).to_string(index=False))


if __name__ == "__main__":
    main()
