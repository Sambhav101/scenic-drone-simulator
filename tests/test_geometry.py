"""Hand-checkable tests for drone/geometry.py.

Run from the project root:  venv/bin/python -m pytest tests/test_geometry.py
"""

import math
import pathlib
import sys

import pytest

# Make "import drone" work no matter where pytest is started from.
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from drone.geometry import (  # noqa: E402
    distance_between_points,
    nearest_obstacle,
    point_to_box_distance,
)


from tests.helpers import make_box  # noqa: E402


def test_point_straight_out_from_a_face():
    # Box spans x in [-1, 1]. Point at x = 4 is 3 m from the +x face.
    assert point_to_box_distance((4, 0, 0), make_box()) == pytest.approx(3.0)


def test_point_above_the_roof():
    # Box spans z in [-1, 1]. Point at z = 1.5 is 1/2 m above the roof.
    assert point_to_box_distance((0.3, -0.4, 1.5), make_box()) == pytest.approx(0.5)


def test_point_nearest_to_an_edge():
    # Past the +x face by 3 and past the +y face by 4, level with the box:
    # nearest point is on the vertical edge, distance = 5 (3-4-5 triangle).
    assert point_to_box_distance((4, 5, 0), make_box()) == pytest.approx(5.0)


def test_point_nearest_to_a_corner():
    # Past each face by 1, 2 and 2 -> sqrt(1 + 4 + 4) = 3.
    assert point_to_box_distance((2, 3, 3), make_box()) == pytest.approx(3.0)


def test_point_inside_and_on_surface_is_zero():
    assert point_to_box_distance((0.2, 0.1, -0.5), make_box()) == 0.0
    assert point_to_box_distance((1, 0, 0), make_box()) == 0.0


def test_box_not_at_origin_with_unequal_sides():
    # Box centre (10, 20, 15), size 8 x 12 x 30: spans x 6..14, y 14..26, z 0..30.
    box = make_box(centre=(10, 20, 15), size=(8, 12, 30))
    assert point_to_box_distance((16, 20, 5), box) == pytest.approx(2.0)   # 2 m east of the x = 14 wall
    assert point_to_box_distance((10, 20, 31), box) == pytest.approx(1.0)  # 1 m above the roof
    assert point_to_box_distance((10, 11, 10), box) == pytest.approx(3.0)  # 3 m south of the y = 14 wall


def test_box_turned_90_degrees_swaps_its_sides():
    # Size 2 (own x) by 10 (own y). Turned 90 degrees, the long side lies along world x.
    box = make_box(size=(2, 10, 2), yaw=math.pi / 2)
    # World point (7, 0, 0): the box now reaches x = 5, so distance 2.
    assert point_to_box_distance((7, 0, 0), box) == pytest.approx(2.0)
    # World point (0, 3, 0): the box now reaches only y = 1, so distance 2.
    assert point_to_box_distance((0, 3, 0), box) == pytest.approx(2.0)


def test_box_turned_45_degrees():
    # A 2 x 2 square turned 45 degrees is a diamond whose corner points along
    # world +x at distance sqrt(2) from the centre.
    box = make_box(yaw=math.pi / 4)
    assert point_to_box_distance((3, 0, 0), box) == pytest.approx(3 - math.sqrt(2))
    # Along the diagonal direction (1, 1)/sqrt(2) the diamond shows a flat face
    # 1 m from the centre: a point 4 m out along it is 3 m from that face.
    out = 4 / math.sqrt(2)
    assert point_to_box_distance((out, out, 0), box) == pytest.approx(3.0)


def test_yaw_direction_is_counter_clockwise():
    # Long thin box (own x length 10) turned +30 degrees: its long axis points
    # to (cos 30, sin 30). A point 7 m along that direction is 2 m past its end;
    # the mirror-image point (other side of the x axis) is farther away.
    box = make_box(size=(10, 0.2, 0.2), yaw=math.radians(30))
    along = (7 * math.cos(math.radians(30)), 7 * math.sin(math.radians(30)), 0)
    mirror = (along[0], -along[1], 0)
    assert point_to_box_distance(along, box) == pytest.approx(2.0)
    assert point_to_box_distance(mirror, box) > 2.5


def test_nearest_obstacle_picks_the_closest_box():
    boxes = [
        make_box(name="far", centre=(100, 0, 0)),
        make_box(name="near", centre=(5, 0, 0)),
    ]
    distance, name = nearest_obstacle((0, 0, 0), boxes)
    assert name == "near"
    assert distance == pytest.approx(4.0)   # near box spans x in [4, 6]


def test_nearest_obstacle_with_no_boxes():
    distance, name = nearest_obstacle((0, 0, 0), [])
    assert distance == math.inf
    assert name == "none"


def test_distance_between_points():
    assert distance_between_points((0, 0, 0), (2, 3, 6)) == pytest.approx(7.0)


def test_touched_obstacle_only_counts_points_on_a_box():
    from drone.geometry import touched_obstacle
    wall = make_box("building_3", (0, 0, 10), (2, 2, 20))
    assert touched_obstacle([(1.03, 0, 5)], [wall], 0.05) == "building_3"
    assert touched_obstacle([(5, 5, 0.0), (1.2, 0, 5)], [wall], 0.05) is None    # ground point; 0.2 m away
    assert touched_obstacle([], [wall], 0.05) is None


def test_closest_point_on_a_turned_box():
    from drone.geometry import box_frame_to_world, closest_point_on_box, world_to_box_frame
    box = make_box("b", (10, 0, 5), (4, 2, 10), yaw=math.pi / 2)            # 2 m wide in x, 4 m long in y
    assert closest_point_on_box((0, 0, 3), box) == pytest.approx((9, 0, 3))
    assert closest_point_on_box((10, 10, 20), box) == pytest.approx((10, 2, 10))
    assert closest_point_on_box((10, 0, 5), box) == pytest.approx((10, 0, 5))     # inside: itself
    assert box_frame_to_world(world_to_box_frame((3.0, -7.0, 0.0), box)[:2], box) == pytest.approx((3, -7))
