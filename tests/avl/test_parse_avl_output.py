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