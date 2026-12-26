from pathlib import Path

import pandas as pd
import pytest

from acdesign.avl.parse_avl_output import (
    parse_stability_derivatives,
    parse_strip_force_df,
    parse_strip_positions,
    parse_total_forces,
    with_strip_positions,
)

DATA = Path(__file__).parents[1] / "data"


def test_parse_strip_forces():
    file = Path(f"{DATA}/strip_forces.out")
    sfdf = parse_strip_force_df(file)
    assert isinstance(sfdf, pd.DataFrame)
    assert len(sfdf) == 200




def test_strip_forces_from_older_avl(tmp_path):
    """avl/avl.exe writes no Xle or Zle, "c cl" for c_cl and no centre of pressure
    near zero lift; the element forces have the positions."""
    new = parse_strip_force_df(DATA / "strip_forces.out")
    strips, elements = [], []
    for line in (DATA / "strip_forces.out").read_text().splitlines():
        words = line.split()
        if words[:2] == ["j", "Xle"]:
            line = line.replace("Xle", "").replace("Zle", "").replace("c_cl", "c cl")
        elif len(words) == 15 and words[0].isdigit():
            elements += [f"    Xle = {words[1]}    Ave. Chord   = {words[4]}   Incidence  =    0.0000 deg",
                         f"    Yle = {words[2]}    Strip Width  =    0.1   Strip Area =    {words[5]}",
                         f"    Zle = {words[3]}    Strip Dihed. =    0.0000"]  # fmt: skip
            line = " ".join(w for i, w in enumerate(words) if i not in (1, 3, *([14] if words[0] == "7" else [])))
        strips.append(line)
    (tmp_path / "fs.out").write_text("\n".join(strips) + "\n")
    (tmp_path / "fe.out").write_text("\n".join(elements) + "\n")
    old = parse_strip_force_df(tmp_path / "fs.out")
    assert "Xle" not in old
    assert old["C.P.x/c"].isna().sum() == 1
    new.loc[new.j == 7, "C.P.x/c"] = float("nan")
    pd.testing.assert_frame_equal(with_strip_positions(old, tmp_path / "fe.out")[new.columns], new)
    with pytest.raises(ValueError, match="same strips"):
        with_strip_positions(old.iloc[1:], tmp_path / "fe.out")
    assert len(parse_strip_positions(tmp_path / "fe.out")) == len(new)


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
