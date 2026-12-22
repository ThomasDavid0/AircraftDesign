from pathlib import Path

import pandas as pd

from acdesign.avl.parse_avl_output import (
    parse_stability_derivatives,
    parse_strip_force_df,
    parse_total_forces,
)

DATA = Path(__file__).parents[1] / "data"


def test_parse_strip_forces():
    file = Path(f"{DATA}/strip_forces.out")
    sfdf = parse_strip_force_df(file)
    assert isinstance(sfdf, pd.DataFrame)
    assert len(sfdf) == 200




def test_pase_total_forces():
    file = Path(f"{DATA}/total_forces.out")
    data = parse_total_forces(file)
    assert data["CLtot"] == 0.9


def test_parse_stability_derivatives():
    file = Path(f"{DATA}/stability_derivatives.out")
    data = parse_stability_derivatives(file)
    assert isinstance(data, dict)
    assert len(data)==62


def test_parse_negative_value_without_space(tmp_path):
    """AVL writes "CDff  =-0.0000578" when a negative number fills its field."""
    file = tmp_path / "total_forces.out"
    file.write_text(
        " Vortex Lattice Output -- Total Forces\n"
        "  CLff  =   0.02234     CDff  =-0.0000578    | Trefftz\n"
    )
    assert parse_total_forces(file) == {"CLff": 0.02234, "CDff": -0.0000578}
