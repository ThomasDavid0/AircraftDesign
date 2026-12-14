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
