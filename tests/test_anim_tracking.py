"""analysis/anim_tracking_3d.py: the helpers behind the 3D animation (no drawing)."""

import math

import numpy as np
import pytest
from shapely.geometry import box as square

from analysis.anim_tracking_3d import (animation_settings, clipped_box_faces, frame_plan, hidden_clock, modes_at,
                                      quadrotor_faces, travel_headings, view_azimuth)
from analysis.animation import frame_rows
from tests.helpers import make_box


def test_hidden_clock_counts_up_while_hidden_and_resets_when_seen():
    times = np.array([0.0, 1.0, 2.0, 3.0, 4.0, 5.0])
    visible = np.array([True, False, False, True, False, False])
    assert hidden_clock(times, visible) == pytest.approx([0, 1, 2, 0, 1, 2])


def test_heading_follows_travel_and_is_kept_while_standing():
    times = np.arange(0, 3.01, 0.1)
    xs = np.where(times <= 1.5, times, 1.5)        # walks east for 1.5 s at 1 m/s, then stops
    ys = np.zeros_like(times)
    headings = travel_headings(times, xs, ys)
    assert headings[10] == pytest.approx(0.0)
    assert headings[-1] == pytest.approx(0.0)       # stopped: heading kept
    north = travel_headings(times, np.zeros_like(times), times)
    assert north[20] == pytest.approx(math.pi / 2)


def test_mode_is_the_latest_logged_one():
    modes = modes_at(np.array([0.0, 0.5, 1.0, 2.5]), np.array([0.0, 1.0, 2.0]), ["follow", "reacquire", "follow"])
    assert modes == ["follow", "follow", "reacquire", "follow"]


def test_building_is_cut_to_the_window_and_height():
    building = make_box("building_0", (10, 0, 20), (10, 10, 40))      # x 5..15, 40 m tall
    faces = clipped_box_faces(building, square(-10, -10, 10, 10), top=30)
    corners = np.array([point for face in faces for point in face])
    assert corners[:, 0].min() == pytest.approx(5) and corners[:, 0].max() == pytest.approx(10)
    assert corners[:, 2].max() == pytest.approx(30)
    assert len(faces) == 2 + 4
    assert clipped_box_faces(building, square(50, 50, 60, 60), top=30) == []


def test_quadrotor_is_centred_and_turns_with_heading():
    faces = quadrotor_faces((1.0, 2.0, 8.0), heading=0.0, scale=8.0)
    hubs = [np.mean(face, axis=0) for face in faces[1::2]]
    assert np.mean(hubs, axis=0) == pytest.approx([1.0, 2.0, 8.0 + 0.16])
    assert math.dist(hubs[0][:2], (1.0, 2.0)) == pytest.approx(0.18 * 8.0, rel=0.02)
    turned = quadrotor_faces((1.0, 2.0, 8.0), heading=math.pi / 2, scale=8.0)
    assert np.mean(turned[1], axis=0)[:2] == pytest.approx(np.mean(faces[3], axis=0)[:2])


def test_frame_rows_take_one_row_per_period_and_the_last():
    times = np.arange(0, 1.001, 0.008)
    rows = frame_rows(times, 0.2)
    assert rows[0] == 0 and rows[-1] == len(times) - 1
    assert np.diff(times[rows])[:-1] == pytest.approx(0.2, abs=0.008)


def test_view_is_from_behind_the_overall_travel():
    assert view_azimuth(np.array([0.0, 5.0, 10.0]), np.array([0.0, 3.0, 0.0])) == pytest.approx(180)   # walks east
    assert view_azimuth(np.array([0.0, 0.0]), np.array([0.0, 10.0])) == pytest.approx(270)            # walks north


def test_frame_plan_slows_down_and_holds_around_the_closest_approach():
    settings = animation_settings()
    times = np.round(np.arange(0, 20.0001, 0.008), 3)
    rows, slow = frame_plan(times, settings, focus=10.0)
    shown = times[rows]
    focus_frames = np.flatnonzero(np.isclose(shown, 10.0, atol=0.008))
    assert len(focus_frames) == int(round(settings["hold_closest_s"] * settings["fps"])) + 1
    assert slow[focus_frames].all() and not slow[0] and not slow[-1]
    window = (shown >= 8.0) & (shown <= 11.0)
    assert np.diff(np.unique(shown[window])).max() <= 0.05 + 0.008
    assert shown[0] == 0 and shown[-1] == 20.0 and (np.diff(shown) >= 0).all()
    assert len(frame_plan(times, settings)[0]) < len(rows)                 # no focus: no slow part

