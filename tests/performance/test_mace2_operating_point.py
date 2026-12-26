"""One MACE2 operating point through the whole performance pipeline: AVL trim,
strip lift, UIUC polars, drag build-up and propulsion.

It pins numbers rather than behaviour, so that a refactor cannot move the MACE2
results unnoticed. The point is option 1 in level flight at 16 m/s and 6000 m:
every strip is inside the polar data there, and profile, induced and parasitic
drag each make up at least a fifth of the total, so a change in any one shows.

If a change is meant to move these numbers, regenerate the sweeps and summary
with examples/solar_plane/mace2/mace2_options.py, then copy the new values here
from the 16 m/s row of mace2_option1.csv and say why they moved.
"""

import shutil
from pathlib import Path

import pytest
from pytest import approx

from acdesign.environment import AVL_PROGRAM

MACE2 = Path(__file__).parents[2] / "examples" / "solar_plane" / "mace2"
U = 16.0  # m/s

needs_avl = pytest.mark.skipif(
    shutil.which(AVL_PROGRAM) is None and not Path(AVL_PROGRAM).is_file(),
    reason=f"AVL not found at {AVL_PROGRAM}",
)

# Relative tolerances. AVL prints strip chord, area, cl and cd to 4 decimals.
# Moving all of them at random by up to one unit in the last place, more than
# another build or platform should, moves cd and power by up to 0.10% and
# induced drag, whose strip cd are small, by up to 0.32%. The tolerances are
# about twice that. Parasitic drag uses only AVL's alpha, so it is held tighter.
TOTAL = 2e-3
INDUCED = 6e-3
PARASITE = 1e-5

# The 16 m/s row of mace2_option1.csv (sweep of 2026-12-08)
EXPECTED = {
    "alpha": (3.05981, TOTAL),  # degrees
    "cl": (0.426444, TOTAL),
    "cd": (0.0325917, TOTAL),
    "cd_low": (0.0296095, TOTAL),
    "cd_high": (0.0352624, TOTAL),
    "profile_cd": (0.0186729, TOTAL),
    "induced_cd": (0.00672485, INDUCED),
    "parasite_cd": (0.00719387, PARASITE),
    "power": (158.370, TOTAL),  # W, electrical
    "power_low": (138.115, TOTAL),
    "power_high": (200.480, TOTAL),
    "eta_prop": (0.713036, TOTAL),
    "rpm": (4928.61, TOTAL),
}


@pytest.fixture(scope="module")
def option1():
    with pytest.MonkeyPatch.context() as mp:
        mp.syspath_prepend(str(MACE2))  # the examples are not a package
        import mace2_design as md

        return md.build(md.OPTIONS["Option 1"])


def test_mace2_option1_inputs(option1):
    # these need no AVL, so they are checked even where it is missing
    assert option1.design.mass == 8.0
    assert option1.design.altitude == 6000.0
    assert option1.aircraft.S == approx(2.1785, rel=1e-6)  # m^2
    assert option1.npanels == 92
    assert option1.solar_power == approx(230.0)  # W, 2.5 W per cell


@needs_avl
def test_mace2_option1_level_flight(option1, tmp_path):
    res = option1.aircraft.calculate_design_point(option1.atm, U, avl_workspace=tmp_path)

    assert res["converged"] and res["valid"]
    assert res["propulsion_feasible"]
    moved = {
        k: f"{res[k]:.6g}, expected {v:.6g} ({res[k] / v - 1:+.2%})"
        for k, (v, rel) in EXPECTED.items()
        if res[k] != approx(v, rel=rel)
    }
    assert not moved
