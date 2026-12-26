"""The made-up flights give back the aircraft they were made with."""

from pathlib import Path

import geometry as g
import pandas as pd
import pytest
from pytest import approx

pytest.importorskip("pvlib")
pytest.importorskip("flightdata")

from acdesign.flighttest import cards  # noqa: E402
from acdesign.flighttest.fit import fit_logs  # noqa: E402
from acdesign.flighttest.rehearse import Truth, rehearse  # noqa: E402
from acdesign.live import Aircraft  # noqa: E402

MACE2 = Path(__file__).parents[2] / "examples" / "solar_plane" / "mace2" / "mace2_aircraft.json"


def test_the_fit_finds_the_rehearsal_aircraft(tmp_path):
    ac = Aircraft.from_json(MACE2)
    mission = cards.calibration_mission(g.GPS(-22.0, -67.0, 100.0), cards.test_airspeeds(ac.model, n=4), course=240)
    files = rehearse(ac, mission, tmp_path, pd.Timestamp("2027-01-05 15:00", tz="UTC"))
    assert [f.name for f in files] == ["rehearsal_powered.tlog", "rehearsal_glides.tlog"]
    r = fit_logs(ac, files)
    t = Truth()
    assert r.logs[0].calibration.scale == approx(t.airspeed_scale, abs=0.01)
    p = r.models["flight"].propulsion["likely"]
    assert p.efficiency == approx(t.efficiency, rel=0.05) and p.off_power == approx(t.off_power, abs=1)
    lift, re = 0.7, 4e5
    ratio = r.models["flight"].polars["likely"].cd(lift, re) / ac.model.polars["likely"].cd(lift, re)
    assert ratio == approx(t.drag, rel=0.04)
