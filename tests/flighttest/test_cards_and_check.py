"""The test cards, the pre-flight check and the MACE2 files they start from."""

import json
import socket
import subprocess
import sys
from pathlib import Path

import geometry as g
import numpy as np
import pandas as pd
import pytest
from pytest import approx

pytest.importorskip("pvlib")
pytest.importorskip("flightdata")

from acdesign.avl.avl_runner import AVLError, run_avl  # noqa: E402
from acdesign.flighttest import cards, check  # noqa: E402
from acdesign.live import Aircraft  # noqa: E402
from acdesign.mission.environment import Site  # noqa: E402
from acdesign.mission.waypoints import Goto, SetSpeed, read_waypoints  # noqa: E402

ROOT = Path(__file__).parents[2]
FOLDER = ROOT / "examples" / "solar_plane" / "mace2"
MACE2 = FOLDER / "mace2_aircraft.json"
FORECASTS = ROOT / "tests" / "data" / "forecasts"
HOME = g.GPS(52.0, -1.0, 100.0)


def has_avl(tmp_path) -> bool:
    try:
        run_avl(["QUIT"], tmp_path)
    except AVLError:
        return False
    return True


@pytest.fixture(scope="module")
def ac():
    return Aircraft.from_json(MACE2)


@pytest.fixture
def mission(ac, tmp_path):
    m = cards.calibration_mission(HOME, cards.test_airspeeds(ac.model, n=4), course=90, leg=800)
    return m.to_waypoints(tmp_path / "cal.waypoints")


@pytest.fixture
def params(tmp_path):
    p = tmp_path / "mace2.param"
    p.write_text("# saved\nROLL_LIMIT_DEG,30\nAIRSPEED_CRUISE 12\nWP_LOITER_RAD,80\n")
    return p


def test_airspeeds_are_above_the_stall_and_inside_the_polar(ac):
    for alt in (0, 4100):
        v = cards.test_airspeeds(ac.model, altitude=alt)
        assert len(v) == 6 and v[0] >= cards.MIN_STALL * cards.stall_eas(ac.model, altitude=alt)
        c = cards.card(ac.model, s=cards.CardSettings(altitude=alt))
        lo, hi = ac.model.polars["likely"].cl_range
        assert c.cl.between(lo, hi).all()
        assert (c.power_low <= c.power_likely).all() and (c.power_likely <= c.power_high).all()
    # the same EAS at 4100 m needs more power: the true airspeed is higher
    assert cards.stall_eas(ac.model, altitude=4100) == approx(cards.stall_eas(ac.model), rel=1e-6)


def test_the_calibration_mission_flies_opposite_legs_over_home(ac, mission):
    m = read_waypoints(mission)
    legs = m.legs(80, 100)
    speeds = [leg.airspeed for leg in legs if isinstance(leg, SetSpeed)]
    v = cards.test_airspeeds(ac.model, n=4)
    assert speeds[1:-1] == [v[2], v[3], v[1], v[0]]  # the middle first, the slowest last
    p = [(leg.x, leg.y) for leg in legs if isinstance(leg, Goto)][:4]
    assert np.array(p) == approx(np.array([[-400, -75], [400, -75], [400, 75], [-400, 75]]), abs=1.0)


def test_the_card_says_what_is_not_confirmed(ac):
    text = cards.to_markdown(ac)
    assert "Not for flight yet" in text and "mass" in text and "prediction" in text


def by_name(checks):
    return {c.name: c for c in checks}


def free_port(kind=socket.SOCK_STREAM):
    with socket.socket(socket.AF_INET, kind) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def test_check_a_mission(mission, params, tmp_path):
    kw = dict(launch=pd.Timestamp("2027-01-05 12:00", tz="UTC"), folder=tmp_path / "none", udp=free_port(socket.SOCK_DGRAM),
              page=free_port())  # fmt: skip
    c = by_name(check.run_checks(MACE2, mission, params=params, **kw))
    assert c["mission, likely"].status == check.OK and c["forecast"].status == check.WARN
    assert "placeholders" in c["dimensions"].text and c["model"].status == check.WARN
    # ArduPlane's 45 degrees of bank leaves too little stall margin at the slowest airspeed
    c = by_name(check.run_checks(MACE2, mission, **kw))
    assert c["parameters"].status == check.WARN and "stall margin" in c["mission, likely"].text
    # more wind than the slowest airspeed
    c = by_name(check.run_checks(MACE2, mission, params=params, wind=11, **kw))
    assert c["mission, likely"].status == check.FAIL and "ground speed" in c["mission, likely"].text


def test_check_finds_broken_files_and_busy_ports(mission, tmp_path):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("0.0.0.0", 0))
        assert check.check_port(s.getsockname()[1], "UDP").status == check.FAIL
    bad = tmp_path / "bad.json"
    bad.write_text(json.dumps({"model": "nowhere.json"}))
    assert by_name(check.run_checks(bad))["aircraft file"].status == check.FAIL
    zero = cards.calibration_mission(g.GPS(0.0, 0.0, 0.0), [12.0]).to_waypoints(tmp_path / "zero.waypoints")
    assert "home" in by_name(check.run_checks(MACE2, zero))["mission"].text
    (tmp_path / "x.param").write_text("ROLL_LIMIT_DEG\n")
    with pytest.raises(ValueError, match="line 1"):
        check.read_params(tmp_path / "x.param")


def test_check_uses_a_cached_forecast(ac, tmp_path):
    """The forecast the live tool would find offline, for the flight's place and time."""
    raw = json.loads(next(FORECASTS.glob("*.json")).read_text(encoding="utf-8"))
    raw["acdesign"]["kind"] = "forecast"
    site = Site(-22.95, -67.80, 4000.0, "UTC", "home")
    from acdesign.mission.forecast import _cache_name

    a = raw["acdesign"]
    start, end = pd.Timestamp(a["start"]), pd.Timestamp(a["end"])
    a["start"] = str(start - pd.Timedelta(days=4))  # as if it held the days before, which the window asks for
    name = _cache_name("forecast", site, start, end, a.get("model"), pd.Timestamp(a["fetched"]))
    (tmp_path / name).write_text(json.dumps(raw))
    launch = pd.Timestamp("2026-02-10 14:00", tz="UTC")
    c, fc = check.check_forecast(site, launch, 13, tmp_path)
    assert fc is not None and "none cached" not in c.text
    m = cards.calibration_mission(site.gps, [12.0, 14.0])
    r = by_name(check.check_mission(ac, m, site, launch, fc, params={"ROLL_LIMIT_DEG": 30.0}))
    assert "in the forecast" in r["mission, likely"].text


def test_mace2_files_match_the_dimensions(tmp_path):
    if not has_avl(tmp_path):
        pytest.skip("AVL not available (set AVL_PROGRAM)")
    sys.path.insert(0, str(FOLDER))
    try:
        import mace2_as_built as b
        import mace2_design as d

        with pytest.raises(SystemExit) as e:
            b.main(["--check"])
        assert e.value.code == 0

        # with an option's dimensions, the as-built builder makes that option's aircraft
        o = d.OPTIONS["Option 1"]
        c = b.read_dimensions()
        c["wing"] |= dict(centre_span=2.16, outer_span=2.42, root_chord=0.51, tip_chord=0.38, cells=84)
        c["tail"] |= dict(span=1.12, chord=0.23, cells=8, fin_height=0.4, fin_chord=0.2)
        c["mass"]["takeoff"] = o.mass
        c["propulsion"] |= dict(diameter_in=o.prop_diameter_in, pitch_in=o.prop_pitch_in)
        a, m = d.build(o), b.as_built(c)
        assert m.npanels == a.npanels and m.main_wing.wing.S == approx(a.main_wing.wing.S)
        at = [x.aircraft.fast_airspeed_sweep(x.atm, 15, 16, 1, avl_workspace=tmp_path) for x in (a, m)]
        assert at[1].cd.to_numpy() == approx(at[0].cd.to_numpy(), rel=1e-6)
        assert at[1].power.to_numpy() == approx(at[0].power.to_numpy(), rel=1e-6)
    finally:
        sys.path.remove(str(FOLDER))


@pytest.fixture
def as_built(tmp_path, monkeypatch):
    """The builder with its local folder in tmp_path."""
    monkeypatch.syspath_prepend(str(FOLDER))
    import mace2_as_built as b

    monkeypatch.setattr(b, "LOCAL", tmp_path / "local" / "mace2" / "mace2_as_built.toml")
    return b


def test_a_section_that_does_not_exist_is_refused(as_built, tmp_path):
    p = tmp_path / "d.toml"
    text = as_built.DIMENSIONS.read_text(encoding="utf-8")
    p.write_text(text.replace("confirmed = []", 'confirmed = ["wings"]'), encoding="utf-8")
    with pytest.raises(ValueError, match="wings"):
        as_built.read_dimensions(p)


def test_the_committed_dimensions_cannot_be_confirmed(as_built, tmp_path, monkeypatch):
    p = tmp_path / "public.toml"
    text = as_built.DIMENSIONS.read_text(encoding="utf-8")
    p.write_text(text.replace("confirmed = []", 'confirmed = ["wing"]'), encoding="utf-8")
    monkeypatch.setattr(as_built, "DIMENSIONS", p)
    with pytest.raises(ValueError, match="public"):
        as_built.read_dimensions(p)


def test_real_dimensions_stay_in_the_local_folder(as_built, tmp_path):
    if not has_avl(tmp_path):
        pytest.skip("AVL not available (set AVL_PROGRAM)")
    before = {f: f.read_bytes() for f in FOLDER.glob("mace2_*.json")}
    as_built.main(["--init"])
    with pytest.raises(SystemExit):  # never over the measured values
        as_built.main(["--init"])
    text = as_built.LOCAL.read_text(encoding="utf-8")
    as_built.LOCAL.write_text(text.replace("confirmed = []", 'confirmed = ["wing"]'), encoding="utf-8")
    as_built.main([])
    ac = Aircraft.from_json(as_built.LOCAL.with_name("mace2_aircraft.json"))
    assert "wing" not in ac.unconfirmed and "mass" in ac.unconfirmed
    assert {f: f.read_bytes() for f in before} == before


def test_git_ignores_the_work_data():
    paths = ["local/mace2/mace2_as_built.toml", "examples/solar_plane/mace2/flight_test_data/fit/aircraft.json",
             "flight2.bin", "00000012.BIN", "flight2.tlog", "mace2.param"]  # fmt: skip
    try:
        r = subprocess.run(["git", "check-ignore", *paths], cwd=ROOT, capture_output=True, text=True)
    except FileNotFoundError:
        pytest.skip("no git")
    if r.returncode == 128:
        pytest.skip("not a git checkout")
    assert r.stdout.split() == paths


def test_airspeeds_the_autopilot_would_ignore_fail_the_check(ac, mission):
    """ArduPlane ignores a DO_CHANGE_SPEED outside AIRSPEED_MIN to AIRSPEED_MAX."""
    legs = read_waypoints(mission).legs()
    v = sorted({leg.airspeed for leg in legs if isinstance(leg, SetSpeed)})
    limits = lambda lo, hi: by_name(check.check_airspeeds(ac, legs, check.SimSettings(), dict(AIRSPEED_MIN=lo, AIRSPEED_MAX=hi)))  # noqa: E731
    assert limits(v[0], v[-1]) == {}
    assert f"{v[-1]:g} m/s, outside" in limits(v[0], v[-1] - 1)["airspeeds"].text
    assert limits(v[0] + 0.5, 30)["airspeeds"].status == check.FAIL
    assert "stall" in limits(8.0, 30)["airspeeds"].text  # the model's is at 7.8


def test_the_check_allows_for_an_unflown_model(ac, mission):
    m, launch = read_waypoints(mission), pd.Timestamp("2027-01-05 12:00", tz="UTC")
    c = by_name(check.check_mission(ac, m, Site(52.0, -1.0, 100.0), launch, params={"ROLL_LIMIT_DEG": 30.0}))
    likely, twice = (int(c[f"mission, {k}"].text.split("at ")[1].split("%")[0]) for k in ("likely", "twice the power"))
    assert twice < likely - 5
    assert any("no motor power limit" in x.text for x in check.check_model(ac))


def test_a_sensor_that_misreads_is_in_the_card(ac):
    """True over logged 0.95: the sensor reads high, so the stall shows at a higher airspeed."""
    from dataclasses import replace

    high = replace(ac, setup=replace(ac.setup, airspeed_scale=0.95))
    row = lambda t: float(next(x for x in t.splitlines() if x.startswith("| Stall, wings")).split("|")[2])  # noqa: E731
    assert row(cards.to_markdown(high)) == approx(row(cards.to_markdown(ac)) / 0.95, abs=0.1)
