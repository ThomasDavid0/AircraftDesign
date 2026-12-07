import shutil
from pathlib import Path

import geometry as g
import pytest

from acdesign.aircraft import Wing, WingPanel
from acdesign.airfoils import Airfoil
from acdesign.avl.avl_runner import AVLError, run_avl
from acdesign.environment import AVL_PROGRAM

pytestmark = pytest.mark.skipif(
    shutil.which(AVL_PROGRAM) is None and not Path(AVL_PROGRAM).is_file(),
    reason=f"AVL not found at {AVL_PROGRAM}",
)


def test_cambered_wing_airfoil_file_found(tmp_path, monkeypatch):
    # The default workspace is somewhere else, so a .dat file written there
    # would not be found by AVL running in tmp_path.
    import acdesign.environment

    monkeypatch.setattr(acdesign.environment, "AVL_WORKSPACE", str(tmp_path / "default"))

    def alpha_for_cl(airfoil, workspace):
        wing = Wing("w", g.P0(), [WingPanel.trapz_crct(2.0, 0.3, 0.3, airfoils={0: airfoil})])
        loads, _ = wing.run_avl([0.5], workspace)  # raises AVLError if a file is not found
        return loads.Alpha.iloc[0]

    flat = alpha_for_cl(Airfoil.flat(), tmp_path / "flat")
    cambered = alpha_for_cl(Airfoil.local("SG6041"), tmp_path / "sg6041")

    assert [p.name for p in (tmp_path / "sg6041").glob("*.dat")] == ["SG6041.dat"]
    assert not (tmp_path / "default").exists()
    # The SG6041 camber line gives lift at zero alpha, so CL 0.5 needs less alpha
    # than on a flat plate (about 2.7 deg less with this geometry).
    assert cambered < flat - 2.0


def test_missing_airfoil_file_raises(tmp_path):
    (tmp_path / "geom.avl").write_text(
        "\n".join(
            [
                "test", "0.0", "0 0 0", "0.6 0.3 2.0", "0.0 0.0 0.0",
                "SURFACE", "w", "8 1.0 12 1.0", "YDUPLICATE", "0.0",
                "SECTION", "0 0 0 0.3 0", "AFILE", "missing.dat",
                "SECTION", "0 1 0 0.3 0", "AFILE", "missing.dat",
            ]
        )
    )
    with pytest.raises(AVLError, match="not found|File OPEN error"):
        run_avl(["load geom.avl", "QUIT"], tmp_path)
