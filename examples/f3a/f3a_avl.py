from pathlib import Path
from loguru import logger
import numpy as np
import pandas as pd

from acdesign.environment import avl_workspace
from acdesign.avl.avl_runner import run_avl
from acdesign.avl.parse_avl_output import (
    parse_total_forces,
)
from box_kite import box_kite

AVL_WORKSPACE = avl_workspace()


aircraft = box_kite()

# aircraft.plot().show()

Path(AVL_WORKSPACE, "geom.avl").write_text("\n".join(aircraft.dump_avl()))


#  A lpha        ->  alpha       =   0.000
#  B eta         ->  beta        =   0.000
#  R oll  rate   ->  pb/2V       =   0.000
#  P itch rate   ->  qc/2V       =   0.000
#  Y aw   rate   ->  rb/2V       =   0.000
#  D1  flap      ->  flap        =   0.000
#  D2  aileron   ->  aileron     =   0.000
#  D3  sflap     ->  sflap       =   0.000
#  D4  elevator  ->  elevator    =   0.000
#  D5  rudder    ->  rudder      =   0.000


def setup_flapped_case(name: str, cl: float, cy: float):
    return [
        "a a 0",
        "b b 0",
        f"d1 c {cl}", 
        f"d3 s {cy}", 
        "d4 pm 0", 
        "d5 ym 0", 
        "d2 rm 0", 
        f"N {name}"]


def setup_unflapped_case(name: str, cl: float, cy: float):
    return [
        f"a c {cl}",
        f"b s {cy}",
        "d1 d1 0", 
        "d3 d3 0", 
        "d4 pm 0", 
        "d5 ym 0", 
        "d2 rm 0", 
        f"N {name}"
    ]


def run_case(name: str):
    return ["x", f"ft total_forces_{name}.out", f"st stability_derivatives{name}.out"]


arspd = 20
g_force = 1.0
roll_angle = 0.0
Cly = g_force * 9.81 * sum(aircraft.mass.m) / (0.5 * 1.225 * arspd**2 * aircraft.S)


output = [
    "load geom.avl",
    "oper",
]
flapped_cases = {}
unflapped_cases = {}
for i, roll_angle in enumerate(np.linspace(0, np.pi, 11)):
    case_name = f"flapped_{np.degrees(roll_angle):.0f}"
    logger.info(f"Running AVL case: {case_name}")
    output += setup_flapped_case(
        case_name, np.cos(roll_angle) * Cly, np.sin(roll_angle) * Cly
    )
    output += run_case(case_name)
    flapped_cases[case_name] = (Cly, roll_angle)

    case_name = f"unflapped_{np.degrees(roll_angle):.0f}"
    logger.info(f"Running AVL case: {case_name}")
    output += setup_unflapped_case(
        case_name, np.cos(roll_angle) * Cly, np.sin(roll_angle) * Cly
    )
    output += run_case(case_name)
    unflapped_cases[case_name] = (Cly, roll_angle)



output += [" "]
output += ["QUIT"]
logger.info("\n".join(output))

# AVL asks before overwriting an output file, which would desynchronise the
# command stream, so remove old outputs first.
for case in [*flapped_cases, *unflapped_cases]:
    Path(AVL_WORKSPACE, f"total_forces_{case}.out").unlink(missing_ok=True)
    Path(AVL_WORKSPACE, f"stability_derivatives{case}.out").unlink(missing_ok=True)

run_avl(output, timeout=3600)  # ~30 s per case for this geometry

flapped_results = dict()
for case, (cly, roll_angle) in flapped_cases.items():
    flapped_results[case] = dict(
        roll_angle=roll_angle,
        **parse_total_forces(Path(AVL_WORKSPACE, f"total_forces_{case}.out")),
    )
unflapped_results = dict()
for case, (cly, roll_angle) in unflapped_cases.items():
    unflapped_results[case] = dict(
        roll_angle=roll_angle,
        **parse_total_forces(Path(AVL_WORKSPACE, f"total_forces_{case}.out")),
    )


pd.DataFrame(flapped_results).to_csv(Path(__file__).parent / "f3a_avl_flapped_results.csv")
pd.DataFrame(unflapped_results).to_csv(Path(__file__).parent / "f3a_avl_unflapped_results.csv")
