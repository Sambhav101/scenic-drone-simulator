"""drone/video.py: the camera orientation maths (no Webots)."""

import math

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from drone.video import (choose_camera_position, default_video_settings, field_of_view, look_at, view_rotation,
                         with_video)
from tests.helpers import make_box

# The Viewpoint orientation written in drone/worlds/city.wbt and city_video.wbt.
WORLD_ORIENTATION = (-0.2445038449734737, 0.5902844985873289, 0.7692737357538559, 0.9878610573978007)


def as_matrix(orientation):
    return Rotation.from_rotvec(np.array(orientation[:3]) * orientation[3]).as_matrix()


def test_default_view_is_the_world_files_view():
    settings = default_video_settings()
    orientation, direction = view_rotation(settings["view_heading_deg"], settings["view_pitch_deg"])
    assert as_matrix(orientation) == pytest.approx(as_matrix(WORLD_ORIENTATION))
    assert direction == pytest.approx((1 / math.sqrt(3), 1 / math.sqrt(3), -1 / math.sqrt(3)))


@pytest.mark.parametrize("heading, pitch", [(0, 0), (90, 30), (-135, 75), (200, 89)])
def test_orientation_turns_the_camera_axis_onto_the_viewing_direction(heading, pitch):
    orientation, direction = view_rotation(heading, pitch)
    matrix = as_matrix(orientation)
    assert matrix @ [1, 0, 0] == pytest.approx(direction)
    assert np.linalg.norm(direction) == pytest.approx(1)
    assert (matrix @ [0, 1, 0])[2] == pytest.approx(0, abs=1e-12)    # no roll: the camera's y axis stays level


def test_without_a_video_section_the_recorder_is_used_as_it_is(tmp_path):
    recorder = object()
    assert with_video(None, {"mode": "tracking"}, [], recorder, tmp_path) is recorder
    assert not (tmp_path / "frames").exists()


def test_look_at_points_the_camera_axis_at_the_target():
    camera, target = (10.0, -5.0, 50.0), (-3.0, 7.0, 4.0)
    orientation, direction = view_rotation(*look_at(camera, target))
    to_target = np.subtract(target, camera) / np.linalg.norm(np.subtract(target, camera))
    assert direction == pytest.approx(to_target)
    assert as_matrix(orientation) @ [1, 0, 0] == pytest.approx(to_target)


def test_field_of_view_widens_with_spread_and_stays_in_limits():
    settings = default_video_settings()
    camera = (0.0, 0.0, 100.0)
    close = field_of_view(camera, [(0, 0, 0), (1, 0, 0)], settings)
    apart = field_of_view(camera, [(-20, 0, 0), (20, 0, 0)], settings)
    assert close == settings["min_field_of_view_rad"]
    assert apart == pytest.approx(2 * math.atan(26 / 100))
    assert field_of_view(camera, [(-500, 0, 0), (500, 0, 0)], settings) == settings["max_field_of_view_rad"]


def test_camera_is_placed_where_the_building_does_not_block_the_view():
    # A 60 m tall wall just east of the points hides them from every place east of it.
    wall = make_box("building_0", (6, 0, 30), (2, 200, 60))
    points = [(0, y, 1) for y in (-5, 0, 5)]
    camera = choose_camera_position([wall], points, default_video_settings())
    assert camera[0] < 5 and camera[2] == 50.0    # not behind the wall (x = 5-7)
    assert math.hypot(camera[0], camera[1]) == pytest.approx(70.0)


def test_fixed_camera_without_a_place_gets_one_chosen(tmp_path, monkeypatch):
    import drone.video as video
    made = {}
    monkeypatch.setattr(video, "VideoShooter", lambda supervisor, nodes, recorder, folder, settings: made.update(settings))
    with_video(None, {"video": {"camera": "fixed"}}, [], object(), tmp_path, [], [(0, 0, 1), (10, 0, 1)])
    assert made["camera_position"] == pytest.approx([75.0, 0.0, 50.0])
