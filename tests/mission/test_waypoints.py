import numpy as np
from pytest import approx

from acdesign.mission.waypoints import Goto, Land, Loiter, Pattern, SetSpeed, Takeoff, read_waypoints

WP = """QGC WPL 110
0\t1\t0\t16\t0\t0\t0\t0\t-23.000000\t-67.800000\t4000.000000\t1
1\t0\t3\t22\t15\t0\t0\t0\t0\t0\t300\t1
2\t0\t3\t178\t0\t18\t-1\t0\t0\t0\t0\t1
3\t0\t3\t16\t0\t0\t0\t0\t-22.991000\t-67.800000\t300\t1
4\t0\t3\t16\t0\t0\t0\t0\t-22.991000\t-67.790000\t300\t1
5\t0\t3\t177\t3\t2\t0\t0\t0\t0\t0\t1
6\t0\t3\t18\t3\t0\t-80\t0\t-23.000000\t-67.790000\t400\t1
7\t0\t3\t19\t120\t0\t0\t0\t-23.000000\t-67.790000\t400\t1
8\t0\t3\t17\t0\t0\t100\t0\t-23.000000\t-67.790000\t400\t1
9\t0\t3\t20\t0\t0\t0\t0\t0\t0\t0\t1
"""


def test_read_waypoints(tmp_path):
    p = tmp_path / "m.waypoints"
    p.write_text(WP)
    m = read_waypoints(p)
    assert float(m.home.alt[0]) == 4000 and len(m.items) == 10
    legs = m.legs(wp_loiter_rad=60, rtl_altitude=150)
    kinds = [type(leg).__name__ for leg in legs]
    # takeoff, speed, wp3, wp4, then the jump back to 3 twice, the loiters, unlimited loiter, RTL
    assert kinds == ["Takeoff", "SetSpeed", "Goto", "Goto", "Goto", "Goto", "Goto", "Goto",
                     "Loiter", "Loiter", "Loiter", "Goto", "Land"]  # fmt: skip
    assert isinstance(legs[0], Takeoff) and legs[0].alt == 4300
    assert isinstance(legs[1], SetSpeed) and legs[1].airspeed == 18
    g3 = legs[2]
    assert isinstance(g3, Goto) and g3.y == approx(1001.9, abs=0.5) and g3.x == approx(0, abs=1e-6)
    assert legs[3].x == approx(1024.6, abs=2)
    turns, timed, unlim = legs[8:11]
    assert isinstance(turns, Loiter) and turns.turns == 3 and turns.radius == -80 and turns.alt == 4400
    assert timed.time == 120 and timed.radius == 60 and unlim.unlimited and unlim.radius == 100
    assert legs[-2] == Goto(0.0, 0.0, 4150.0, 9) and isinstance(legs[-1], Land)


def test_round_trip(tmp_path):
    p = tmp_path / "m.waypoints"
    p.write_text(WP)
    m = read_waypoints(p)
    m2 = read_waypoints(m.to_waypoints(tmp_path / "m2.waypoints"))
    assert m2.legs() == m.legs()


def test_pattern_radius_from_speed_and_bank():
    pat = Pattern(0, 0, 15.0, np.radians(30), 4500, 4700, duration=600)
    assert pat.radius == approx(15**2 / (9.80665 * np.tan(np.radians(30))))
    lo = pat.as_loiter()
    assert lo.alt == 4600 and lo.time == 600 and not lo.unlimited


def test_a_script_item_is_read_as_its_pattern(tmp_path):
    import geometry as g

    from acdesign.mission.simulator import _expand_patterns
    from acdesign.mission.waypoints import (
        DO_CHANGE_SPEED, NAV_SCRIPT_TIME, WAYPOINT, Mission, MissionItem, circles_script,
    )  # fmt: skip

    home = g.GPS(-23.0, -67.8, 4000.0)
    items = [MissionItem(0, WAYPOINT, 0, (0, 0, 0, 0), -23.0, -67.8, 4000.0),
             MissionItem(1, DO_CHANGE_SPEED, 3, (0, 18, -1, 0), 0, 0, 0),
             MissionItem(2, WAYPOINT, 3, (0, 0, 0, 0), -22.99, -67.8, 300.0),
             MissionItem(3, NAV_SCRIPT_TIME, 3, (1, 0, -200, 15), 400, 600, 0)]  # fmt: skip
    m = read_waypoints(Mission(home, items, "s").to_waypoints(tmp_path / "s.waypoints"))
    assert len(m.legs()) == 2  # skipped without a describer
    legs = m.legs(scripts={1: circles_script})
    pat = legs[-1]
    assert isinstance(pat, Pattern) and pat.item == 3
    assert (pat.x, pat.y) == (approx(legs[1].x), approx(legs[1].y))  # about the waypoint before
    assert pat.radius == -200 and pat.airspeed == 15 and pat.duration == 600 and pat.height_min == 4400
    ex = _expand_patterns(legs, 12.0)
    assert [type(x).__name__ for x in ex] == ["SetSpeed", "Goto", "SetSpeed", "Loiter", "SetSpeed"]
    assert ex[2].airspeed == 15 and ex[-1].airspeed == 18 and not ex[3].scaled  # back to the speed before


def test_a_waypoint_at_zero_and_a_jump_to_nowhere(tmp_path):
    """Latitude and longitude 0 mean where the aircraft is; a DO_JUMP to an
    item the mission does not have (home, 0, included) is skipped."""
    p = tmp_path / "m.waypoints"
    p.write_text("""QGC WPL 110
0\t1\t0\t16\t0\t0\t0\t0\t-23.000000\t-67.800000\t4000.000000\t1
1\t0\t3\t16\t0\t0\t0\t0\t-22.991000\t-67.800000\t300\t1
2\t0\t3\t16\t0\t0\t0\t0\t0\t0\t350\t1
3\t0\t3\t177\t0\t2\t0\t0\t0\t0\t0\t1
4\t0\t3\t177\t9\t2\t0\t0\t0\t0\t0\t1
""")
    a, b = read_waypoints(p).legs()
    assert (b.x, b.y, b.alt) == (a.x, a.y, 4350.0)


def test_a_ground_speed_command_is_not_an_airspeed(tmp_path):
    """ArduPlane takes DO_CHANGE_SPEED type 1 as its minimum ground speed, and -2 as back to the cruise airspeed."""
    f = tmp_path / "s.waypoints"
    f.write_text("QGC WPL 110\n0\t1\t0\t16\t0\t0\t0\t0\t52\t-1\t100\t1\n1\t0\t3\t178\t1\t8\t0\t0\t0\t0\t0\t1\n"
                 "2\t0\t3\t178\t0\t14\t0\t0\t0\t0\t0\t1\n3\t0\t3\t178\t0\t-2\t0\t0\t0\t0\t0\t1\n")  # fmt: skip
    assert [(leg.item, leg.airspeed) for leg in read_waypoints(f).legs()] == [(2, 14.0), (3, None)]
