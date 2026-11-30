"""score_tracking.score_run on a small synthetic run folder."""

import csv
import json

import pytest

from analysis.score_tracking import score_run


def write_csv(path, columns, rows):
    with open(path, "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(columns)
        writer.writerows(rows)


def test_only_walking_rows_are_scored(tmp_path):
    # Take-off row (walking = 0) is 0.1 m from a building and would fail safety; it must be ignored.
    # Walking rows, 1 s apart over 0..6 s: closest building 2 m, farthest 10 m, always visible (s = 3).
    trace = [[0.0, 0.0, 0, 0.1, 5, 3]] + [[1.0 + k, float(k), 1, 2 + k, 10 - k, 3] for k in range(7)]
    write_csv(tmp_path / "trace.csv",
              ["sim_time", "walk_time", "walking", "dist_nearest_building", "dist_horizontal_to_person",
               "drone_margin"], trace)
    write_csv(tmp_path / "controller.csv", ["walk_time", "mode"],
              [[0, "climb"], [1, "follow"], [2, "follow"], [3, "reacquire"], [4, "follow"]])
    (tmp_path / "summary.json").write_text(json.dumps(
        {"seed": 7, "walk_start_s": 1.0, "takeoff_timed_out": False, "wall_clock_s": 1.0}))
    row = score_run(tmp_path)
    assert float(row["safety"]) == pytest.approx(1.5)      # 2 - 1/2
    assert float(row["near"]) == pytest.approx(5)          # 15 - 10
    assert float(row["seen"]) == pytest.approx(3)
    assert row["satisfied"] and row["failed_parts"] == "none"
    assert float(row["reacquire_fraction"]) == pytest.approx(0.25)   # 1 of the 4 rows after the walk began
