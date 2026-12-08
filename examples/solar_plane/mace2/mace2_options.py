"""MACE2 design options 1-3: their full AVL sweeps and the performance summary.

The options are mace2_design.OPTIONS, built by mace2_design.build. Each option's
full airspeed sweep is kept in mace2_option<i>.csv, with the cache key it was run
for (mace2_design.sweep_key: the aero fields, the AVL input and a hash of the
code) in mace2_sweeps.json. A sweep whose key no longer matches is stale and is
run again, then aircraft_performance_summary.md is written from mace2_design.mission.

Run from anywhere:
    python examples/solar_plane/mace2/mace2_options.py           # rerun stale sweeps, write the summary
    python examples/solar_plane/mace2/mace2_options.py --check   # only say which sweeps are stale
    python examples/solar_plane/mace2/mace2_options.py --rerun   # rerun every sweep
"""

import argparse
import json
import shutil
import sys
from dataclasses import dataclass

import numpy as np
import pandas as pd

import mace2_design as md

KEYS = md.HERE / "mace2_sweeps.json"
SUMMARY = md.HERE / "aircraft_performance_summary.md"


@dataclass
class Option:
    """An option's aircraft, its committed full sweep and its battery."""

    name: str
    craft: md.Mace2
    results: pd.DataFrame

    @property
    def design(self) -> md.Mace2Design:
        return self.craft.design

    @property
    def aircraft(self):
        return self.craft.aircraft

    @property
    def main_wing(self):
        return self.craft.main_wing

    @property
    def hstab(self):
        return self.craft.hstab

    @property
    def npanels(self) -> int:
        return self.craft.npanels

    @property
    def cells(self) -> int:
        return self.design.battery_cells

    @property
    def capacity(self) -> float:
        return self.design.battery_capacity


def load(name: str) -> Option:
    """An option with its committed sweep, e.g. load("Option 1")."""
    return Option(name, md.build(md.OPTIONS[name]), pd.read_csv(md.OPTION_SWEEPS[name]))


def stored_keys() -> dict:
    return json.loads(KEYS.read_text()) if KEYS.exists() else {}


def stale_options() -> dict[str, str]:
    """{option: why} for the options whose committed sweep is missing or was
    run for a different key."""
    keys = stored_keys()
    stale = {}
    for name, d in md.OPTIONS.items():
        if not md.OPTION_SWEEPS[name].exists():
            stale[name] = "no sweep"
        elif keys.get(name) != md.sweep_key(md.build(d)):
            stale[name] = "inputs or code changed"
    return stale


def run_sweeps(names) -> None:
    keys = stored_keys()
    for name in names:
        m = md.build(md.OPTIONS[name])
        key = md.sweep_key(m)
        shutil.rmtree(md.CACHE / key, ignore_errors=True)
        print(f"{name}: running {len(md.speeds(m.design))} speeds in AVL")
        md.sweep(m).to_csv(md.OPTION_SWEEPS[name], index=False)
        keys[name] = key
        KEYS.write_text(json.dumps(keys, indent=1, sort_keys=True) + "\n")


# -- the summary ------------------------------------------------------------------


def _value(mission: dict, key: str, sub=None):
    v = mission.get(key)
    if isinstance(v, dict):
        v = v.get(sub)
    return None if v is None else float(v)


def _figure(mission: dict, key: str, fmt: str, unit: str = "", sub=None) -> str:
    """The likely value with the low-high range in brackets."""
    v = _value(mission["likely"], key, sub)
    if v is None:
        return "—"
    if np.isinf(v):
        return "unlimited"
    lo, hi = _value(mission["low"], key, sub), _value(mission["high"], key, sub)
    if lo is None or hi is None:
        return f"{v:{fmt}}{unit}"
    lo, hi = sorted((lo, hi))
    hi_s = "unlimited" if np.isinf(hi) else f"{hi:{fmt}}"
    return f"{v:{fmt}}{unit} ({lo:{fmt}}–{hi_s})"


def _speeds(us) -> str:
    """9, 10, 11 -> "9–11 m/s"; gaps are listed."""
    us = sorted(float(u) for u in us)
    runs, start = [], us[0]
    for a, b in zip(us, us[1:] + [None]):
        if b is None or b - a > 1.01:
            runs.append(f"{start:g}" if a == start else f"{start:g}–{a:g}")
            if b is not None:
                start = b
    return ", ".join(runs) + " m/s"


def _shared(options: list[Option], field: str):
    values = {getattr(o.design, field) for o in options}
    if len(values) > 1:
        raise ValueError(f"The options differ in {field} ({values}): the summary assumes one value")
    return values.pop()


def summary_markdown(options: list[Option]) -> str:
    missions = {o.name: md.mission(o.craft, o.results) for o in options}
    geos = {o.name: o.craft.geometry() for o in options}
    alt = f"{_shared(options, 'altitude'):.0f} m"
    climb = f"{_shared(options, 'climb_height'):.0f} m in {_shared(options, 'climb_time_min'):.0f} min, no sun"
    cell_power = _shared(options, "cell_power")

    def battery(o: Option) -> str:
        d = o.design
        return f"{d.battery_cells}S {d.battery_capacity:g} Ah" + (
            f": {d.battery_pack}" if d.battery_pack else " (pack layout not specified)"
        )

    def prop(o: Option) -> str:
        d = o.design
        return d.prop_table or f"{d.prop_diameter_in:g}×{d.prop_pitch_in:g}"

    def efficiency(o: Option) -> str:
        m = missions[o.name]["likely"]
        return f"{m['climb_eta_prop']:.2f} × {m['climb_eta_motor']:.2f}"

    def geo(key, fmt, unit=""):
        return lambda o: f"{geos[o.name][key]:{fmt}}{unit}"

    def fig(key, fmt, unit="", sub=None):
        return lambda o: _figure(missions[o.name], key, fmt, unit, sub)

    rows = [  # group, parameter, condition, cell
        ("Aircraft", "Mass", "—", lambda o: f"{o.design.mass:.1f} kg"),
        ("", "Wingspan, $b$", "—", geo("span", ".2f", " m")),
        ("", "Wing area, $S$", "—", geo("area", ".2f", " m²")),
        ("", "Aspect ratio, AR", "—", geo("aspect_ratio", ".2f")),
        ("", "Battery", "—", battery),
        ("Solar", "Solar panels", "—", geo("npanels", ".0f")),
        ("Airspeed", "Landing", "4000 m, CL 0.7", geo("landing_speed", ".2f", " m/s")),
        ("", "Max. solar", alt, fig("max_solar_speed", ".2f", " m/s")),
        ("Climb", "Climb speed (min. power)", alt, lambda o: f"{missions[o.name]['likely']['climb_speed']:.0f} m/s"),
        ("", "Climb power", climb, fig("climb_power", ".0f", " W")),
        ("Propulsion", "Propeller", "—", prop),
        ("", "Climb rpm", f"{alt}, climb speed", lambda o: f"{missions[o.name]['likely']['climb_rpm']:.0f}"),
        ("", "Climb efficiency, prop × motor", f"{alt}, climb speed", efficiency),
        ("Energy", "Capacity used", climb, fig("climb_capacity", ".2f", " Ah")),
        ("", "Cruise capacity remaining", "To 30% reserve", fig("cruise_capacity", ".2f", " Ah")),
        ("Endurance Post Climb", "No-sun endurance", f"{alt}, 20 m/s", fig("endurance_no_sun", ".0f", " min", 20)),
        ("", "No-sun endurance", f"{alt}, 30 m/s", fig("endurance_no_sun", ".0f", " min", 30)),
        ("", "Solar-assisted endurance", f"{alt}, 30 m/s", fig("endurance_sun", ".0f", " min", 30)),
    ]
    names = [o.name for o in options]
    lines = [
        "| **Group** | **Parameter** | **Condition** | " + " | ".join(f"**{n}**" for n in names) + " |",
        "|---|---|---|" + "---:|" * len(names),
    ]
    for group, parameter, condition, cell in rows:
        g = f"**{group}**" if group else ""
        lines.append(f"| {g} | {parameter} | {condition} | " + " | ".join(cell(o) for o in options) + " |")

    # where the sweeps leave the polar data, from the sweeps themselves
    dropped, margin, high_re = [], [], []
    for o in options:
        r, m = o.results, missions[o.name]["likely"]
        out = r.loc[~r.cl_in_range.astype(bool) | r.re_below_range.astype(bool)]
        if len(out):
            ratios = ", ".join(f"{x:.2f}" for x in out.max_cl_clmax)
            dropped.append(f"{_speeds(out.u)} for {o.name.lower()} (cl/clmax {ratios})")
        at_climb = r.loc[np.isclose(r.u, m["climb_speed"])]
        if len(at_climb):
            margin.append(f"{at_climb.max_cl_clmax.iloc[0]:.2f} ({o.name.lower()}, {m['climb_speed']:.0f} m/s)")
        if m.get("high_re_speeds"):
            high_re.append(f"{_speeds(m['high_re_speeds'])} for {o.name.lower()}")

    generated = [
        f"- {cell_power:g} W per solar cell, 4.0 V per battery cell, no sun during the climb.",
        "- Speeds where a wing strip's cl is above the tripped polar data, or its Re below it, are left out: "
        + ("; ".join(dropped) if dropped else "none")
        + ". The tripped polars' clmax is lower than the clean ones'. At the climb speed, cl/clmax is "
        + ", ".join(margin)
        + ": the minimum-power speed sits close to the edge of the data, so the climb speed would be "
        "chosen with more margin in practice.",
        "- Some strips' Re is above the polar data at "
        + ("; ".join(high_re) if high_re else "no speed")
        + ". There the highest-Re table is used, which slightly overestimates profile drag. The SD8020T2 "
        "data has only two Re tables (61k, 203k) and its trip is at 25% chord, so the tail drag is the "
        "least well supported part of the wing drag.",
    ]
    return "\n".join(
        [
            "# Aircraft Performance Summary",
            "",
            "Generated by `mace2_options.py` from the full AVL sweeps in `mace2_option*.csv` and the "
            "designs in `mace2_design.py` (`OPTIONS`); do not edit it by hand. Each figure is the likely "
            "value, with the range in brackets: the drag range and the propulsion range combined "
            "root-sum-square (`power_low` and `power_high` in the sweeps; `power_drag_*` and "
            "`power_prop_*` hold each on its own). Mass is a design input, not from a mass budget "
            "(`docs/tasks/mace2-mass-budget.md`).",
            "",
            *lines,
            "",
            "## Assumptions and data limits",
            "",
            ASSUMPTIONS.strip(),
            *generated,
            "",
        ]
    )


ASSUMPTIONS = """
- Drag is an a-priori build-up with no flight calibration. The main wing and tailplane are covered in cells, so their profile drag uses tripped polars: SG6041T, and SD8020T2 for the tail. The fins use the clean SD8020. The parasitic drag is itemised in `mace2_drag.py`: pod, booms, junctions, control-surface gaps, sensors, antennas and horns, each with a source and a range. The fixed 0.007 fitted to the MACE0 glides is gone.
- Profile drag interpolates the UIUC tables: a PCHIP curve through each Re table's points, linear in log(Re) between tables, and no extrapolation in Cl. Until 2026-12-07 a degree-4 polynomial was fitted to each table (Cd RMS error 0.0028, max 0.012 against SG6041T). The change moved the total cd by −5% to +6% depending on speed (higher at 12–15 m/s, lower at 16–23 m/s), raised the max solar speed by 0.3–0.4 m/s and moved the other figures by about 1%. AVL's lift slope (CLAF) is now a least-squares line through each lift table's points with Cl −0.3 to 0.5.
- The drag range combines each item's range and each surface condition's profile-drag range root-sum-square. Induced drag is taken as exact. The propulsion range (below) is combined with the drag range root-sum-square, power by power and figure by figure (`mission` in `mace2_design.py`).
- Propulsion is the preliminary-design model, as the props and motors are not chosen yet (`docs/plans/propulsion-model.md`). The prop is `MomentumPropeller`: momentum theory for the prop's diameter times a profile efficiency of 0.80 (range 0.68–0.84), fitted to APC's 12x6E, 16x10E and 21x13E tables. It puts the disk-loading penalty in the climb, so the climb efficiency is lower than the cruise efficiency and a bigger prop helps. Against the APC 16x10E (options 1 and 3) and 21x13E (option 2) tables it gives power within 3% from 11 to 30 m/s. The motor and ESC are a fixed 0.85 (range 0.80–0.88), a placeholder.
- Until 2026-12-07 the propulsive efficiency was a fixed 0.6 × 0.85 = 0.51. The change lowered level-flight power by 8–20% (most at high speed: −18% to −20% at 30 m/s), raised the climb power by 8–16% (option 1 470 → 542 W, option 2 632 → 683 W, option 3 589 → 681 W) and moved the climb speed up by 1 m/s for options 1 and 3. The max solar speed rose by about 1.6–1.8 m/s and the 20 m/s endurance by 1–8 min. The propulsion range widens every band, mostly on the high-power side.
- **These propulsion figures are probably optimistic.** APC's tables are computed, not measured. The MACE0 powered flights gave an overall efficiency of about 0.47 at sea level (rechecked with today's drag: 0.43–0.51 across its range); the same model for MACE0 (two 12×6 props) gives about 0.65, so measured power is 1.37× the model's, above even its high-power end. The gap is largest at low speed and light thrust. The gap is not explained yet (slipstream drag, motors and ESCs at part load, real props below APC's figures) and is not applied here.
- Solar-assisted endurance is the cruise energy divided by (power needed − solar power).
"""


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--check", action="store_true", help="only say which sweeps are stale")
    group.add_argument("--rerun", action="store_true", help="rerun every sweep")
    args = parser.parse_args(argv)

    stale = {n: "--rerun" for n in md.OPTIONS} if args.rerun else stale_options()
    for name, why in stale.items():
        print(f"{name}: sweep is stale ({why})")
    if args.check:
        return 1 if stale else 0
    run_sweeps(stale)
    SUMMARY.write_text(summary_markdown([load(n) for n in md.OPTIONS]))
    print(f"Wrote {SUMMARY.name}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
