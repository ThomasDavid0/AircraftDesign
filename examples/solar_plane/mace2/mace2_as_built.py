"""MACE2 as built: from its dimensions to the files the flight-test tools load.

This repository is public, so the mace2_as_built.toml next to this script only
ever holds placeholders. The real dimensions go in a copy in local/mace2/, which
git ignores:

    uv run python examples/solar_plane/mace2/mace2_as_built.py --init   # once: makes the copy
    uv run python examples/solar_plane/mace2/mace2_as_built.py          # after each change to it

Without the copy (or with --placeholders) the placeholders are used. It runs the
fast airspeed sweeps (one coarse AVL run each, a few seconds in all) at sea
level, 4000 m and 6000 m, and writes next to the dimensions it read:

- mace2_predicted.json: the performance model (PerformanceModel), prediction only;
- mace2_aircraft.json: the aircraft file for acdesign-live, acdesign-check,
  acdesign-cards and acdesign-fit, naming the sections not yet confirmed.

--check writes nothing, and fails if the committed files do not match the
committed placeholders. Needs AVL (the repository's own on Linux and Windows, or
AVL_PROGRAM); the tools that load the files do not.
"""

import argparse
import json
import sys
import tomllib
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

import geometry as g
import numpy as np
from loguru import logger

from acdesign.aircraft.wing import Wing
from acdesign.aircraft.wing_panel import WingPanel
from acdesign.atmosphere import Atmosphere
from acdesign.performance.drag import TRIPPED
from acdesign.performance.fit import model_from_prediction
from acdesign.performance.model import PerformanceModel
from acdesign.performance.solar import SolarArray
from acdesign.solar_wing import SolarWing, pw
from mace2_design import INCH, Mace2, Mace2Design, _airfoils, assemble, propulsion

HERE = Path(__file__).parent
DIMENSIONS = HERE / "mace2_as_built.toml"
LOCAL = HERE.parents[2] / "local" / "mace2" / DIMENSIONS.name  # the real ones, ignored by git
MODEL = "mace2_predicted.json"
AIRCRAFT = "mace2_aircraft.json"
SECTIONS = ("wing", "tail", "bodies", "mass", "propulsion", "solar", "battery", "autopilot")
# Sweeps: altitude (m) and true airspeeds (m/s), about the same EAS range at each
SWEEPS = {0: (7.0, 26.0), 4000: (8.5, 30.0), 6000: (9.5, 34.0)}
# W, the electronics on the propulsion battery: what MACE0 drew with the motor
# off (docs/plans/mission-model.md, phase 1). To be measured on MACE2.
AVIONICS_POWER = 12.0
# Relative, for --check. The files are made on Linux; the older AVL in avl.exe gives
# values up to 0.12% different.
TOLERANCE = 3e-3 if sys.platform == "win32" else 1e-6


def read_dimensions(path: Path = DIMENSIONS) -> dict:
    c = tomllib.loads(path.read_text(encoding="utf-8"))
    unknown = set(c["confirmed"]) - set(SECTIONS)
    if unknown:
        raise ValueError(f"{path.name}: confirmed has {', '.join(sorted(unknown))}; the sections are {', '.join(SECTIONS)}")
    if c["confirmed"] and path.resolve() == DIMENSIONS.resolve():
        raise ValueError(f"{path.name} is in a public repository and holds placeholders only: run with --init and put the "
                         f"confirmed dimensions in {LOCAL}")  # fmt: skip
    return c


def unconfirmed(c: dict) -> list[str]:
    return [s for s in SECTIONS if s not in c["confirmed"]]


def as_built(c: dict) -> Mace2:
    """The aircraft with the dimensions in c (read_dimensions)."""
    w, t, b, p = c["wing"], c["tail"], c["bodies"], c["propulsion"]
    d = Mace2Design(
        flap_w=w["flap_chord"], aileron_w=w["aileron_chord"], elevator_w=t["elevator_chord"],
        fin_height=t["fin_height"], fin_chord=t["fin_chord"], tail_arm=t["arm"],
        pod_length=b["pod_length"], pod_diameter=b["pod_diameter"], boom_diameter=b["boom_diameter"],
        mass=c["mass"]["takeoff"], prop_diameter_in=p["diameter_in"], prop_pitch_in=p["pitch_in"],
        prop_table=p["prop_table"], motor_efficiency=p["motor_efficiency"],
        battery_cells=c["battery"]["cells"], battery_capacity=c["battery"]["capacity"],
        cell_power=c["solar"]["cell_power"],
    )  # fmt: skip
    wing_airfoil, tail_airfoil = _airfoils()
    main_wing = Wing("main_wing", g.P0(), [
        WingPanel.trapz_crct(w["centre_span"], w["root_chord"], w["root_chord"], airfoils={0: wing_airfoil}, surface=TRIPPED),
        WingPanel.trapz_crct(w["outer_span"], w["root_chord"], w["tip_chord"], 0.25, airfoils={0: wing_airfoil}, surface=TRIPPED),
    ])  # fmt: skip
    hstab = Wing("hstab", g.P0(), [
        WingPanel.trapz_crct(t["span"], t["chord"], t["chord"], airfoils={0: tail_airfoil}, surface=TRIPPED)
    ])  # fmt: skip
    m = assemble(d, SolarWing(main_wing, w["cells"], w["flap_chord"], w["aileron_chord"]),
                 SolarWing(hstab, t["cells"], t["elevator_chord"], t["elevator_chord"]))  # fmt: skip
    if p["props"] != 1:
        m.aircraft = replace(m.aircraft, propulsion=replace(propulsion(d), n=p["props"]))
    return m


def predicted_model(c: dict) -> PerformanceModel:
    m = as_built(c)
    sweeps = []
    with TemporaryDirectory() as ws:
        for alt, (lo, hi) in SWEEPS.items():
            atm = Atmosphere.alt(alt)
            sweeps.append((atm, m.aircraft.fast_airspeed_sweep(atm, lo, hi, 0.5, avl_workspace=Path(ws) / str(alt))))
    model = model_from_prediction(
        m.aircraft, sweeps, name="MACE2 predicted", idle_power=AVIONICS_POWER, off_power=AVIONICS_POWER,
        source="mace2_as_built.py from the dimensions in mace2_as_built.toml; itemised drag, not calibrated; momentum "
        "propeller unless a table is named; no motor power limit",
    )  # fmt: skip
    model.source["dimensions"] = {k: v for k, v in c.items() if k != "confirmed"}
    eff = c["solar"]["cell_power"] / (1000 * pw**2)
    model.solar = SolarArray.flat(
        (c["wing"]["cells"] + c["tail"]["cells"]) * pw**2,
        {"low": 1.1 * eff, "likely": eff, "high": 0.9 * eff},
        source=f"{c['solar']['cell_power']} W per cell at 1000 W/m^2, +-10% assumed, not measured; all cells taken as flat",
    )
    return model


def aircraft_file(c: dict) -> dict:
    p, b = c["propulsion"], c["battery"]
    return dict(
        model=MODEL,
        mass=c["mass"]["takeoff"],
        battery=dict(cells=b["cells"], capacity=b["capacity"], resistance=b["resistance"], chemistry=b["chemistry"],
                     reserve=b["reserve"], name=f"MACE2 {b['cells']}S {b['capacity']} Ah"),  # fmt: skip
        propulsion_batteries=c["autopilot"]["propulsion_batteries"],
        solar_batteries=c["autopilot"]["solar_batteries"],
        airspeed_scale=1.0,
        props=dict(n=p["props"], diameter=round(p["diameter_in"] * INCH, 4)),
        unconfirmed=unconfirmed(c),
    )


def _difference(a, b) -> float:
    """The largest relative difference between two saved files' numbers; inf if
    anything else in them differs."""
    if isinstance(a, dict) and isinstance(b, dict):
        return max((_difference(a[k], b[k]) for k in a), default=0.0) if a.keys() == b.keys() else np.inf
    if isinstance(a, list) and isinstance(b, list):
        return max((_difference(x, y) for x, y in zip(a, b)), default=0.0) if len(a) == len(b) else np.inf
    if isinstance(a, float) or isinstance(b, float):
        return 0.0 if np.isclose(a, b, rtol=0, atol=1e-9, equal_nan=True) else float(abs(a - b) / max(abs(a), abs(b)))
    return 0.0 if a == b else np.inf


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    which = ap.add_mutually_exclusive_group()
    which.add_argument("--init", action="store_true", help=f"copy the placeholders to {LOCAL}, to be filled in")
    which.add_argument("--placeholders", action="store_true", help="use the committed placeholders even if the local copy is there")
    which.add_argument("--check", action="store_true", help="write nothing; fail if the committed files are out of date")
    a = ap.parse_args(argv)
    if a.init:
        if LOCAL.exists():
            ap.error(f"{LOCAL} is already there: edit it")
        LOCAL.parent.mkdir(parents=True, exist_ok=True)
        text = DIMENSIONS.read_text(encoding="utf-8")
        head = "# MACE2's real dimensions. Work data: git ignores this folder, keep it that way.\n"
        LOCAL.write_text(head + text[text.index("# When a section") :], encoding="utf-8")
        print(f"written {LOCAL}: fill it in, then run this again without --init")
        return
    path = DIMENSIONS if a.placeholders or a.check or not LOCAL.exists() else LOCAL
    model_file, aircraft_json = path.with_name(MODEL), path.with_name(AIRCRAFT)
    c = read_dimensions(path)
    logger.disable("acdesign")  # the sweeps' ends run outside the polar data on purpose; those points are dropped
    try:
        model = predicted_model(c)
    finally:
        logger.enable("acdesign")
    if a.check:
        with TemporaryDirectory() as tmp:
            new = json.loads(model.save(Path(tmp) / "m.json").read_text(encoding="utf-8"))
        pairs = ((new, model_file), (aircraft_file(c), aircraft_json))
        d = max(_difference(x, json.loads(f.read_text(encoding="utf-8"))) if f.exists() else np.inf for x, f in pairs)
        same = d <= TOLERANCE
        print(f"{'up to date' if same else 'out of date: run mace2_as_built.py --placeholders'} (largest difference {d:.2g})")
        sys.exit(0 if same else 1)
    model.save(model_file)
    aircraft_json.write_text(json.dumps(aircraft_file(c), indent=2) + "\n", encoding="utf-8")
    print(f"from {path}\nwritten {model_file.name} and {aircraft_json.name} next to it: {model.mass} kg, S {model.S:.2f} m^2, "
          f"CLmax {model.cl_max:.2f}")  # fmt: skip
    if unconfirmed(c):
        print(f"still placeholders: {', '.join(unconfirmed(c))}")


if __name__ == "__main__":
    main()
