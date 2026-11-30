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
