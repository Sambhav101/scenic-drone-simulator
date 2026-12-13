"""analysis/render_shot.py: the geometry behind the rendered replay (beam end, camera choice, smoothing, overlay)."""

import numpy as np

from analysis import render_shot as rs
from drone.geometry import segment_box_entry, segment_hits_box

BOX = {"name": "building_0", "centre": [10.0, 0.0, 5.0], "size": [4.0, 6.0, 10.0], "yaw": 0.0}
TURNED = {"name": "building_1", "centre": [0.0, 10.0, 5.0], "size": [4.0, 6.0, 10.0], "yaw": np.pi / 2}


def test_segment_enters_the_box_at_its_near_face():
    assert np.isclose(segment_box_entry((0, 0, 1), (20, 0, 1), BOX), 8 / 20)
    assert segment_box_entry((0, 5, 1), (20, 5, 1), BOX) is None            # passes beside it
    assert segment_box_entry((0, 0, 12), (20, 0, 12), BOX) is None          # passes over it
    assert segment_box_entry((0, 0, 1), (7, 0, 1), BOX) is None             # stops short of it
    assert segment_box_entry((10, 0, 1), (20, 0, 1), BOX) == 0.0             # starts inside it
    assert segment_hits_box((0, 0, 1), (20, 0, 1), BOX) and not segment_hits_box((0, 5, 1), (20, 5, 1), BOX)


def test_segment_respects_the_yaw_of_the_box():
    # Turned by 90 degrees the box is 6 m wide in x and 4 m deep in y: its near face is at y = 8.
    assert np.isclose(segment_box_entry((2.5, 0, 1), (2.5, 20, 1), TURNED), 8 / 20)
    assert segment_box_entry((3.5, 0, 1), (3.5, 20, 1), TURNED) is None


def test_beam_ends_at_the_target_when_visible_and_at_the_first_wall_when_hidden():
    drone, sight = (0.0, 0.0, 8.0), (20.0, 0.0, 1.0)
    assert np.allclose(rs.beam_end(drone, sight, True, [BOX]), sight)
    end = rs.beam_end(drone, sight, False, [BOX])
    assert np.isclose(end[0], 8.0) and 1.0 < end[2] < 8.0
    assert np.allclose(rs.beam_end(drone, (0.0, 20.0, 1.0), False, [BOX]), (0.0, 20.0, 1.0))   # logged hidden, line clear


def test_smooth_path_lags_a_step_and_ignores_repeated_times():
    times = np.array([0.0, 1.0, 1.0, 2.0])
    out = rs.smooth_path(times, np.array([[0.0], [1.0], [1.0], [1.0]]), 1.0)
    assert out[0, 0] == 0.0 and np.isclose(out[1, 0], 1 - np.exp(-1)) and out[2, 0] == out[1, 0] and out[1, 0] < out[3, 0] < 1.0


def test_camera_is_chosen_on_the_side_that_is_not_blocked():
    settings = {"camera_elevations_deg": (20,), "camera_azimuth_step_deg": 90, "camera_distance_m": 30.0,
                "camera_blocked_share_ok": 0.0}
    focus = np.zeros((5, 3))
    subject = np.tile([0.0, 0.0, 1.0], (5, 1))
    azimuth, elevation, share = rs.choose_camera(focus, (subject,), [BOX], settings)   # the box stands at azimuth 0
    assert azimuth != 0 and elevation == 20 and share == 0.0
    assert rs.blocked_share(focus, (subject,), rs.camera_offset(0, 20, 30.0), [BOX]) == 1.0


def test_overlay_lines_flag_each_broken_rule():
    fine = {"d_o": 2.0, "d_h": 6.0, "clock": 0.0}
    assert [broken for _, _, broken in rs.overlay_lines(fine)] == [False, False, False]
    assert [broken for _, _, broken in rs.overlay_lines({"d_o": 0.15, "d_h": 16.0, "clock": 5.5})] == [True, True, True]
    assert rs.overlay_lines({"d_o": 0.152, "d_h": 6.0, "clock": 0.0})[0][1] == "0.15 m"


def test_building_district_comes_from_its_block():
    blocks = [{"x0": 0, "x1": 10, "y0": 0, "y1": 10, "district": "high"}, {"x0": 10, "x1": 20, "y0": 0, "y1": 10, "district": "low"}]
    assert rs.district_of_building({"centre": [12.0, 5.0, 3.0]}, blocks) == "low"


def test_banner_shows_the_broken_rule_then_the_outcome():
    failed = {"failed": True, "failed_parts": "safety", "closest_m": 0.152, "walk_s": 60.0}
    fine = {"failed": False, "failed_parts": "none", "closest_m": 1.4, "walk_s": 60.0}
    assert rs.banner(failed, {"too_close": True, "d_o": 0.152}, last=False) == (
        "0.15 m from the wall: closer than 0.5 m, safety rule broken", True)
    assert rs.banner(failed, {"too_close": False, "d_o": 2.0}, last=False) is None
    assert rs.banner(failed, {"too_close": False, "d_o": 2.0}, last=True)[0].startswith("Rule broken (safety)")
    assert rs.banner(fine, {"too_close": False, "d_o": 2.0}, last=True) == ("All three rules held for the whole 60 s walk", False)


def test_title_and_speed_label_follow_the_settings():
    assert rs.controller_title({"lead_s": 3.0, "advance_radius_m": None}) == "3 s pursuit lead"
    assert rs.controller_title({"lead_s": None}) == "Baseline controller"
    assert rs.controller_title({"lead_s": 3.0, "advance_radius_m": 2.0}) == "3 s pursuit lead + corner advance"
    assert rs.speed_label(1 / 12, 24) == "2x speed" and rs.speed_label(1 / 24, 24) == "real time"
