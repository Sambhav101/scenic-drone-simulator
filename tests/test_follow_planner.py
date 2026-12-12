"""Tests for drone/follow_planner.py (no Webots)."""

import math

import pytest

from drone.follow_planner import FollowPlanner, default_follow_settings
from drone.geometry import horizontal_clearance, horizontal_distance
from tests.helpers import make_box


def building(centre=(0, 0), size=(10, 10)):
    return make_box("building_0", (centre[0], centre[1], 10), (size[0], size[1], 20))


def seen(p):
    return {"t": 0, "seen": True, "p": list(p)}


HIDDEN = {"t": 0, "seen": False, "p": None}


def test_climbs_over_the_start_first():
    planner = FollowPlanner([building()])
    assert planner.update(0.0, (20, 0, 0.1), None) == (20, 0, 8.0)
    assert planner.mode == "climb"


def test_waits_over_the_start_until_the_person_is_first_seen():
    planner = FollowPlanner([building()])
    planner.update(0.0, (20, 0, 0.1), None)
    # Up at 8 m and drifted 1 m, but nobody seen yet: hold over the start point.
    assert planner.update(5.0, (21, 0, 8), HIDDEN) == (20, 0, 8.0)
    assert planner.mode == "wait"
    planner.update(5.1, (21, 0, 8), seen((30, 0)))
    assert planner.mode == "follow"


def test_follows_six_metres_behind_a_walking_person():
    planner = FollowPlanner([])
    planner.update(0.0, (0, 0, 8), seen((0, 0)))
    planner.update(0.5, (0, 0, 8), seen((0.5, 0)))
    x, y, z = planner.update(1.0, (0, 0, 8), seen((1, 0)))
    # Walking +x at 1 m/s, so behind = 6 m in -x from (1, 0).
    assert planner.mode == "follow"
    assert (x, y, z) == pytest.approx((-5, 0, 8))


def test_behind_point_keeps_clear_of_a_building():
    # Person 2 m east of a 10 x 10 building's face (x = 5), walking east: straight behind
    # (x = 1) is inside the building, so another point on the 6 m circle is chosen.
    planner = FollowPlanner([building()])
    planner.heading = (1.0, 0.0)
    point = planner.behind_point((7, 0), (20, 0))
    assert math.dist(point, (7, 0)) == pytest.approx(6)
    assert horizontal_distance(point, planner.boxes[0]) >= 1.5


def test_reacquire_goes_to_the_last_sighting():
    planner = FollowPlanner([])
    planner.update(0.0, (0, 0, 8), seen((20, 0)))
    x, y, _ = planner.update(1.0, (0, 0, 8), HIDDEN)
    assert planner.mode == "reacquire"
    assert (x, y) == pytest.approx((20, 0))


def test_path_goes_around_a_building_and_keeps_the_margin():
    planner = FollowPlanner([building()])
    route = planner.path((-15, 0), (15, 0))
    assert len(route) > 2                               # straight through is blocked
    for a, b in zip(route, route[1:]):
        assert horizontal_clearance(a, b, planner.boxes[0]) >= 1.5 - 1e-9
    length = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
    # Shortest way round a 10 m square from 15 m either side, at about 1.8 m out: well under 45 m.
    assert 30 < length < 45


def test_clear_straight_line_is_flown_directly():
    planner = FollowPlanner([building()])
    assert planner.path((-15, 20), (15, 20)) == [(-15, 20), (15, 20)]


def test_target_is_not_re_planned_between_periods():
    planner = FollowPlanner([])
    planner.update(0.0, (0, 0, 8), seen((10, 0)))
    first = planner.update(0.01, (0, 0, 8), seen((10, 0)))
    later = planner.update(0.02, (0, 0, 8), seen((30, 0)))   # person jumped, but within 0.1 s
    assert later == first
    assert planner.update(0.2, (0, 0, 8), seen((30, 0))) != first


def test_settings_match_the_report():
    settings = default_follow_settings()
    assert (settings["follow_distance_m"], settings["follow_height_m"], settings["ceiling_m"]) == (6, 8, 20)
    assert settings["building_margin_m"] == 1.5


# ---- improved controller: setpoint slew and safe approach speed ----

def settings(**changes):
    return {**default_follow_settings(), **changes}


def test_slew_limits_how_fast_the_setpoint_moves():
    planner = FollowPlanner([], settings(slew_mps=2.0))
    assert planner.shape(0.0, (0.0, 0.0), None, (10.0, 0.0)) == pytest.approx((0.0, 0.0))   # starts at the drone
    assert planner.shape(0.5, (0.0, 0.0), None, (10.0, 0.0)) == pytest.approx((1.0, 0.0))
    # waypoint now straight up: the setpoint moves 1 m (2 m/s * 0.5 s) toward it, from (1, 0)
    x, y = planner.shape(1.0, (0.0, 0.0), None, (1.0, 10.0))
    assert (x, y) == pytest.approx((1.0, 1.0))


def test_slew_off_passes_the_waypoint_through():
    planner = FollowPlanner([], settings())
    assert planner.shape(0.0, (0.0, 0.0), (3.0, 0.0), (10.0, 5.0)) == (10.0, 5.0)
    assert planner.braking == 0


def test_governor_pushes_the_setpoint_away_when_approaching_a_wall_too_fast():
    wall = building(size=(10, 10))                   # face at x = 5
    planner = FollowPlanner([wall], settings(brake_decel_mps2=1.0, brake_margin_m=1.0, brake_gain=3.0))
    # 2 m from the face, margin 1 m: allowed = sqrt(2 * 1 * 1) = 1.41 m/s toward the wall. Flying 3 m/s toward it.
    x, y = planner.shape(0.0, (7.0, 0.0), (-3.0, 0.0), (0.0, 0.0))
    assert planner.braking == 1
    assert x > 7.0                                    # setpoint now on the far side of the drone, away from the wall
    assert y == pytest.approx(0.0)


def test_governor_leaves_a_slow_or_tangential_motion_alone():
    wall = building(size=(10, 10))
    planner = FollowPlanner([wall], settings(brake_decel_mps2=1.0))
    assert planner.shape(0.0, (7.0, 0.0), (-1.0, 0.0), (0.0, 0.0)) == (0.0, 0.0)    # slow enough
    assert planner.shape(0.1, (7.0, 0.0), (0.0, 3.0), (0.0, 0.0)) == (0.0, 0.0)     # fast, but along the wall
    assert planner.braking == 0


def test_predicted_goal_moves_on_along_the_last_heading():
    planner = FollowPlanner([], settings(predict_horizon_s=4.0))
    for k in range(6):
        planner.update(0.1 * k, (0, 0, 8), seen((0.15 * k, 0)))        # walking +x at 1.5 m/s
    t = 0.5
    x, y, _ = planner.update(t + 2.0, (0, 0, 8), HIDDEN)              # hidden for 2 s
    assert planner.mode == "reacquire"
    assert planner.goal == pytest.approx((0.75 + 1.5 * 2.0, 0.0), abs=0.2)
    planner.update(t + 9.0, (0, 0, 8), HIDDEN)                        # capped at the 4 s horizon
    assert planner.goal == pytest.approx((0.75 + 1.5 * 4.0, 0.0), abs=0.2)


def test_baseline_goal_stays_at_the_last_sighting():
    planner = FollowPlanner([], settings())
    for k in range(6):
        planner.update(0.1 * k, (0, 0, 8), seen((0.15 * k, 0)))
    planner.update(2.5, (0, 0, 8), HIDDEN)
    assert planner.goal == pytest.approx((0.75, 0.0))


def test_filter_moves_a_fraction_of_the_way_each_step():
    planner = FollowPlanner([], settings(filter_tau_s=1.0))
    planner.shape(0.0, (0.0, 0.0), None, (10.0, 0.0))
    assert planner.shape(0.1, (0.0, 0.0), None, (10.0, 0.0)) == pytest.approx((1.0, 0.0))
    assert planner.shape(0.2, (0.0, 0.0), None, (10.0, 0.0)) == pytest.approx((1.0 + 0.9, 0.0))


def test_windowed_slew_acts_only_after_a_follow_to_reacquire_switch():
    planner = FollowPlanner([], settings(slew_mps=1.0, slew_window_s=2.0))
    for k in range(6):
        planner.update(0.1 * k, (0, 0, 8), seen((0.15 * k, 0)))
    follow_x = planner.update(0.6, (0, 0, 8), seen((0.9, 0)))[0]
    assert follow_x == pytest.approx(-5.1, abs=0.3)                     # no slew while following
    jump = planner.update(1.2, (0, 0, 8), HIDDEN)[0]                    # switch: goal jumps to the last sighting
    assert abs(jump - follow_x) == pytest.approx(0.6, abs=0.1) and planner.mode == "reacquire"  # moved <= 1 m/s * 0.6 s toward it
    late = planner.update(5.0, (0, 0, 8), HIDDEN)[0]                    # window over: waypoint itself
    assert late == pytest.approx(planner.waypoint[0])


def test_guard_aware_slew_rate_falls_as_the_drone_nears_a_shadow():
    wall = building(centre=(0, 0), size=(10, 10))
    cfg = settings(slew_near_mps=1.0, slew_far_mps=3.0, slew_ramp_m=4.0)
    planner = FollowPlanner([wall], cfg)
    planner.update(0.0, (0, 0, 8), seen((-20, 0)))
    planner.update(0.1, (-20, 0, 8), seen((-20, 0)))      # open ground, building not between them
    far_rate = planner.slew_rate()
    planner.last_seen = (20.0, 0.0)                        # person behind the building from this drone
    planner.margin = planner.visibility_margin((-20.0, 0.0), 8.0)
    assert planner.margin < 0 and planner.slew_rate() == pytest.approx(1.0)
    assert far_rate == pytest.approx(3.0)                  # open view: no shadow, full speed


def test_setpoint_radius_caps_the_distance_not_the_direction():
    planner = FollowPlanner([], settings(setpoint_radius_m=3.0))
    assert planner.shape(0.0, (1.0, 1.0), None, (1.0, 11.0)) == pytest.approx((1.0, 4.0))
    assert planner.shape(0.1, (1.0, 1.0), None, (2.0, 1.0)) == (2.0, 1.0)      # inside the radius: unchanged


def test_lead_moves_the_follow_goal_along_the_walking_direction():
    def follow_goal(lead):
        planner = FollowPlanner([], settings(lead_s=lead))
        for k in range(11):
            x, _, _ = planner.update(0.1 * k, (0, 0, 8), seen((0.15 * k, 0)))   # walking +x at 1.5 m/s
        return x
    assert follow_goal(None) == pytest.approx(1.5 - 6.0, abs=0.2)                # 6 m behind (1.5, 0)
    assert follow_goal(1.5) == pytest.approx(1.5 - 6.0 + 1.5 * 1.5, abs=0.2)     # led by 1.5 s of travel


def test_corner_advance_aims_past_a_corner_point_the_drone_is_close_to():
    boxes = [building()]                              # 10 x 10 box at the origin
    drone, corner = (4.0, -7.0), (6.8, -6.8)
    route = [drone, corner, (12.0, 0.0)]              # the leg corner -> (12, 0) keeps the margin
    aims = lambda radius, route, at: FollowPlanner(boxes, settings(advance_radius_m=radius)).next_waypoint(route, at)  # noqa: E731
    assert aims(None, route, drone) == corner         # baseline: always the next point
    assert aims(2.0, route, drone) == corner          # 2.8 m from it: not close enough yet
    assert aims(2.0, route, (5.5, -7.0)) == route[2]  # within 2 m of the corner point: aims at the one after
    blocked = [drone, corner, (-12.0, 0.0)]           # that leg would cross the building
    assert aims(2.0, blocked, (5.5, -7.0)) == corner
    assert aims(2.0, [drone, corner], (5.5, -7.0)) == corner     # last point: nothing after it


def test_corner_advance_needs_the_leg_to_keep_the_advance_margin():
    boxes = [building()]
    drone, corner, after = (5.5, -6.4), (6.8, -6.4), (7.0, -3.0)     # the leg to `after` passes 1.1 m from the box
    aims = lambda margin: FollowPlanner(boxes, settings(advance_radius_m=2.0, advance_margin_m=margin)).next_waypoint(  # noqa: E731
        [drone, corner, after], drone)
    assert aims(1.0) == after
    assert aims(1.5) == corner
