"""analysis.switch_analysis: the pure helpers, and analyse_run on a small synthetic run folder."""

import json

import numpy as np
import pytest

from analysis.config import default_config
from analysis.switch_analysis import (
    analyse_run, section5_numbers, span, angle_deg, closing_speeds, find_switches, off_course_time, replanned_index, windowed_rate,
)
from tests.helpers import write_csv


def test_find_switches_only_follow_to_reacquire():
    modes = ["climb", "follow", "reacquire", "reacquire", "follow", "reacquire", "climb", "reacquire"]
    assert find_switches(modes) == [2, 5]


def test_velocity_of_steady_motion_and_zero_at_start():
    t = np.arange(0, 1.0001, 0.05)
    pos = np.column_stack([2 * t, -t])            # 2 m/s in x, -1 m/s in y
    vel = windowed_rate(t, pos, window_s=0.1)
    assert vel[0] == pytest.approx([0, 0])
    assert vel[1:] == pytest.approx(np.tile([2, -1], (len(t) - 1, 1)))


def test_angle_deg():
    assert angle_deg(np.array([1, 0]), np.array([0, 3])) == pytest.approx(90)
    assert angle_deg(np.array([1, 0]), np.array([-1, 0])) == pytest.approx(180)
    assert angle_deg(np.array([1, 1]), np.array([1, -1])) == pytest.approx(90)
    assert angle_deg(np.array([0, 0]), np.array([1, 0])) == 0.0


def test_replanned_index_stays_inside_the_reacquire_stretch():
    t = np.array([0.0, 0.05, 0.1, 0.15])
    assert replanned_index(t, ["reacquire"] * 4, 0, 0.1) == 2
    assert replanned_index(t, ["reacquire", "follow", "reacquire", "reacquire"], 0, 0.1) == 0


def test_off_course_time_counts_steps_pointing_away():
    t = np.array([0.0, 0.1, 0.2, 0.3, 0.4])
    pos = np.zeros((5, 2))
    vel = np.tile([1.0, 0.0], (5, 1))                                    # always flying +x
    waypoint = np.array([[5, 0], [0, 5], [0, 5], [5, 1], [0, 5]], float)  # 90 deg off at steps 1, 2, 4
    assert off_course_time(t, vel, pos, waypoint, 0, 3) == pytest.approx(0.2)    # steps 1 and 2
    assert off_course_time(t, vel, pos, waypoint, 0, 4) == pytest.approx(0.2)    # last step has no length


def test_closing_speed_positive_when_approaching():
    t = np.arange(0, 1.0001, 0.05)
    speed = closing_speeds(t, 5 - 0.5 * t, window_s=0.1)
    assert speed[1:] == pytest.approx(0.5)
    assert closing_speeds(t, 5 + t, window_s=0.1)[1:] == pytest.approx(-1)


@pytest.fixture
def run_folder(tmp_path):
    """Drone flies +x at 1 m/s. Switch at t = 0.5; the logged waypoint stays the Follow one (straight
    ahead) for one more step, then becomes the last-seen point 10 m to the side. Closest approach to a
    building at t = 0.8."""
    times = np.round(np.arange(0, 1.0001, 0.05), 3)
    rows = []
    for t in times:
        mode = "follow" if t < 0.5 else "reacquire"
        target = (0.5, 10) if t >= 0.6 else (10, 0)      # goal and waypoint
        rows.append([t, mode, *target, *target, t, 0])
    write_csv(tmp_path / "controller.csv",
              ["walk_time", "mode", "goal_x", "goal_y", "waypoint_x", "waypoint_y", "x", "y"], rows)
    trace = [[t, 1, 1 + abs(t - 0.8), 7] for t in times]
    write_csv(tmp_path / "trace.csv",
              ["walk_time", "walking", "dist_nearest_building", "dist_horizontal_to_person"], trace)
    (tmp_path / "scene.json").write_text(json.dumps(
        {"walk_speed_mps": 1.2, "params": {"numBuildings": 6}, "follow_settings": {"replan_period_s": 0.1}}))
    return tmp_path


def test_analyse_run_turn_depends_on_which_waypoint(run_folder):
    row = {"seed": "3001", "failed_parts": "safety", "satisfied": "False"}
    replanned = analyse_run(run_folder, row, "replanned")
    at_switch = analyse_run(run_folder, row, "switch_row")
    (switch,) = replanned["switches"]
    assert switch["walk_time_s"] == pytest.approx(0.5)
    assert switch["turn_deg"] == pytest.approx(90)                 # toward (0.5, 10) from (0.5, 0)
    assert at_switch["switches"][0]["turn_deg"] == pytest.approx(0)   # stale Follow waypoint, straight ahead
    assert switch["setpoint_jump_m"] == pytest.approx(np.hypot(9.5, 10))
    assert replanned["layout"] == "city"
    assert replanned["closest_after_switch_s"] == pytest.approx(0.3)
    assert replanned["off_course_s"] == pytest.approx(0.25)      # steps 0.6 .. 0.8, 0.05 s each
    assert replanned["mean_d_h"] == pytest.approx(7)
    assert replanned["max_closing_mps"] == pytest.approx(1)


def test_analyse_run_layout_from_scene_and_nan_without_a_prior_switch(run_folder):
    scene = json.loads((run_folder / "scene.json").read_text())
    scene["params"] = {"layout": "road"}
    (run_folder / "scene.json").write_text(json.dumps(scene))
    write_csv(run_folder / "trace.csv",                       # closest approach at t = 0.2, before the switch
              ["walk_time", "walking", "dist_nearest_building", "dist_horizontal_to_person"],
              [[t, 1, 1 + abs(t - 0.2), 7] for t in np.round(np.arange(0, 1.0001, 0.05), 3)])
    run = analyse_run(run_folder, {"seed": "5001", "failed_parts": "none", "satisfied": "True"}, "replanned")
    assert run["layout"] == "road" and run["satisfied"] and run["failed_parts"] == ["none"]
    assert np.isnan(run["closest_after_switch_s"]) and np.isnan(run["off_course_s"])


def test_span_counts_missing_values():
    assert span([2.0, float("nan"), 0.5]) == "0.5-2.0 (1 without a value)"
    assert span([]) == "none"


def test_section5_numbers_on_the_baseline_runs():
    """Regression check on the real baseline logs (the per-step CSVs are not in git: skip without them)."""
    tracking = default_config()["results"] / "tracking"
    base = tracking / "baseline"
    if not (base / "runs" / "run_000" / "controller.csv").exists():
        pytest.skip("baseline run logs not present")
    claims, _ = section5_numbers(base, tracking / "baseline_contacts", "replanned")
    ours = {claim: value for claim, _, value in claims}
    assert ours["Runs satisfying phi"] == "26 of 40"
    assert ours["Table 2: runs violating safety / near / seen"] == "6 / 9 / 10"
    assert ours["Table 2: runs violating only that part"] == "1 / 3 / 2"
    assert ours["Switches per run, road vs city"].startswith("2.3 vs 1.2 (23 and 37")
    assert ours["Safety runs with a Webots contact"].startswith("5 of 6 logged")
