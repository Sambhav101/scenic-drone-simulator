"""Tests for drone/walk.py."""

import json
import math
from pathlib import Path

import numpy as np
import pytest

from drone.walk import (
    Walk,
    WalkNotFound,
    default_walk_settings,
    generate_walk,
    horizontal_clearance,
    ideal_follower_loses_sight,
    try_walk,
)

from tests.helpers import make_box as shared_make_box  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent


def make_box(name="box", centre=(0, 0, 5), size=(2, 2, 10), yaw=0.0):
    """A 10 m tall building by default (walks are checked at ground level)."""
    return shared_make_box(name, centre, size, yaw)


def city(run=0):
    """Buildings and drone start of a baseline scene (runs 0-29 are random cities)."""
    scene = json.loads((ROOT / f"results/tracking/baseline/runs/run_{run:03d}/scene.json").read_text())
    boxes = [box for box in scene["obstacles"] if box["name"].startswith("building")]
    return boxes, scene["drone_start"]["position"]


def test_clearance_of_a_segment_passing_a_box():
    # Box footprint x, y in [-1, 1]; the segment x = 3 passes 2 m from its face.
    assert horizontal_clearance((3, -5), (3, 5), make_box()) == pytest.approx(2.0)
    assert horizontal_clearance((-5, 0), (5, 0), make_box()) == 0.0
    # Past a corner: nearest point is the corner (1, 1), distance sqrt(2) from (2, 2).
    assert horizontal_clearance((2, 2), (5, 5), make_box()) == pytest.approx(math.sqrt(2))


def test_walk_position_and_heading():
    walk = Walk([(0, 0), (10, 0), (10, 10)], speed=2)
    assert walk.duration == pytest.approx(10)
    assert walk.position(2.5) == pytest.approx([5, 0])
    assert walk.position(7.5) == pytest.approx([10, 5])
    assert walk.position(99) == pytest.approx([10, 10])
    assert walk.heading(7.5) == pytest.approx(math.pi / 2)


def test_ideal_follower_loses_sight_around_a_corner():
    # Box footprint x, y in [-2, 2], 10 m tall. Walking 1 m past its corner (2, -2): when the
    # person is 3 m up the second leg at (3, 0), the follower 6 m behind is at (0, -3); that
    # line passes through (1, -2) on the box face and (1.5, -1.5) inside it, so it is blocked.
    box = make_box(centre=(0, 0, 5), size=(4, 4, 10))
    around = Walk([(-6, -3), (3, -3), (3, 6)], speed=1)
    straight = Walk([(-6, -3), (6, -3)], speed=1)
    settings = default_walk_settings()
    assert ideal_follower_loses_sight(around, [box], settings)
    assert not ideal_follower_loses_sight(straight, [box], settings)


@pytest.mark.parametrize("flight", [0, 3, 7])
def test_generated_walk_meets_the_rules(flight):
    boxes, start = city(flight)
    settings = default_walk_settings()
    walk = generate_walk(boxes, start, speed=1.3, seed=11, settings=settings)
    assert walk.duration == pytest.approx(settings["duration_s"])
    assert np.linalg.norm(walk.waypoints[0] - np.array(start[:2])) == pytest.approx(settings["start_distance_m"])
    for p, q in zip(walk.waypoints, walk.waypoints[1:]):
        assert all(horizontal_clearance(p, q, box) >= settings["clearance_m"] - 1e-9 for box in boxes)
    limit = settings["block_half_m"] - settings["edge_margin_m"]
    assert np.all(np.abs(walk.waypoints) <= limit + 1e-9)
    assert ideal_follower_loses_sight(walk, boxes, settings)


def test_same_seed_same_walk_and_other_seed_other_walk():
    boxes, start = city(0)
    first = generate_walk(boxes, start, 1.0, seed=5)
    again = generate_walk(boxes, start, 1.0, seed=5)
    other = generate_walk(boxes, start, 1.0, seed=6)
    assert np.array_equal(first.waypoints, again.waypoints)
    assert not np.array_equal(first.waypoints, other.waypoints)


def test_no_room_raises():
    # A building that fills the whole block leaves nowhere to walk.
    wall = make_box(size=(200, 200, 10))
    settings = default_walk_settings()
    settings["max_attempts"] = 5
    with pytest.raises(WalkNotFound):
        generate_walk([wall], (0, 0, 0), 1.0, seed=1, settings=settings)


def test_alley_walk_goes_through_the_road_and_round_corners():
    from shapely.geometry import LineString, Polygon
    from drone.geometry import footprint_corners
    from drone.walk import alley_walk
    yaw = 0.6
    first = make_box("building_0", (0, 0, 10), (10, 14, 20), yaw)
    # the second building 5 m to the right of the first (its local +x), same heading
    offset = 10 / 2 + 5 + 8 / 2
    second = make_box("building_1", (offset * math.cos(yaw), offset * math.sin(yaw), 15), (8, 12, 30), yaw)
    drone_start = (-25 * -math.sin(yaw) + 7.5 * math.cos(yaw), -25 * math.cos(yaw) + 7.5 * math.sin(yaw), 0.1)
    settings = {**default_walk_settings(), "route": "alley"}
    walk = alley_walk([first, second], drone_start, 1.0, 3, settings)
    path = LineString(walk.waypoints)
    road = Polygon(footprint_corners(make_box("road", ((5 + 2.5) * math.cos(yaw), (5 + 2.5) * math.sin(yaw), 0),
                                              (5, 12, 1), yaw)))
    assert path.intersects(road)                                        # passes between the buildings
    for box in (first, second):
        assert Polygon(footprint_corners(box)).distance(path) >= 1.0 - 1e-9
    assert len(walk.waypoints) == 5                                     # three tight corners after the road


def test_alley_walk_needs_side_by_side_buildings():
    from drone.walk import WalkNotFound, alley_walk
    first = make_box("building_0", (0, 0, 10), (10, 14, 20), 0.0)
    turned = make_box("building_1", (14, 0, 10), (8, 12, 20), 0.3)
    with pytest.raises(WalkNotFound):
        alley_walk([first, turned], (0, -30, 0.1), 1.0, 0, {**default_walk_settings(), "route": "alley"})


def turn_angles_deg(walk):
    """Heading change at every waypoint, degrees in (-180, 180]."""
    d = np.diff(walk.waypoints, axis=0)
    h = np.arctan2(d[:, 1], d[:, 0])
    return np.degrees(np.angle(np.exp(1j * np.diff(h))))


@pytest.mark.parametrize("style", ["uturn", "zigzag", "curved"])
def test_scene_family_walks_meet_the_rules(style):
    boxes, start = city(0)
    settings = {**default_walk_settings(), "style": style}
    walk = generate_walk(boxes, start, speed=1.3, seed=21, settings=settings)
    assert walk.duration == pytest.approx(settings["duration_s"])
    for p, q in zip(walk.waypoints, walk.waypoints[1:]):
        assert all(horizontal_clearance(p, q, box) >= settings["clearance_m"] - 1e-9 for box in boxes)
    assert ideal_follower_loses_sight(walk, boxes, settings)


def test_uturn_walks_turn_back_zigzags_alternate_and_arcs_are_smooth():
    boxes, start = city(0)
    base = default_walk_settings()
    uturn = np.concatenate([turn_angles_deg(generate_walk(boxes, start, 1.3, seed=s, settings={**base, "style": "uturn"}))
                            for s in range(8)])
    assert np.max(np.abs(uturn)) > 150           # at least one real U-turn
    arcs = np.concatenate([turn_angles_deg(generate_walk(boxes, start, 1.3, seed=s, settings={**base, "style": "curved"}))
                           for s in range(8)])
    assert np.median(np.abs(arcs)) < 10          # one-metre arc steps turn by a few degrees
    # a zigzag with no corner moves: consecutive turns alternate in sign
    zig_settings = {**base, "style": "zigzag", "corner_move_probability": 0.0}
    zig_points = next(w for w in (try_walk([], (0, 0, 0), 1.3, np.random.default_rng(k), zig_settings)
                                  for k in range(50)) if w is not None)
    zig = Walk(zig_points, 1.3)
    turns = turn_angles_deg(zig)
    assert np.all(np.sign(turns[:-1]) != np.sign(turns[1:]))
    assert np.all(60 - 1e-6 <= np.abs(turns[:-1])) and np.all(np.abs(turns[:-1]) <= 110 + 1e-6)


def test_default_style_is_unchanged():
    boxes, start = city(0)
    a = generate_walk(boxes, start, 1.3, seed=5)
    b = generate_walk(boxes, start, 1.3, seed=5, settings={"style": "mixed"})
    assert np.array_equal(a.waypoints, b.waypoints)


def test_unknown_walk_style_is_rejected_up_front():
    boxes, start = city(0)
    with pytest.raises(ValueError, match="unknown walk style"):
        generate_walk(boxes, start, 1.3, seed=0, settings={"style": "spiral"})


def test_occlusion_rule_can_be_switched_off():
    boxes, start = city(0)
    settings = {**default_walk_settings(), "require_occlusion": False}
    walk = generate_walk(boxes, start, 1.3, seed=5, settings=settings)
    assert walk.attempts == 1                     # no walk is rejected for being unoccluded
    assert walk.duration == pytest.approx(settings["duration_s"])
