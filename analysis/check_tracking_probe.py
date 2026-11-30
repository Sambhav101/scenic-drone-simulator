"""Check the tracking probe runs: did the person move, is visibility consistent, did messages arrive?

Run from the project root:   ./venv/bin/python -m analysis.check_tracking_probe [out_dir]
Reads:  <out_dir>/runs/run_NNN/{scene.json, trace.csv, controller.csv, summary.json}
        (default out_dir: results/tracking/probe_v2)
Prints one block per run; writes nothing.
"""

import sys
from pathlib import Path

import numpy as np

from analysis.data_io import column, read_csv_rows
from analysis.stats import longest_true_stretch
from drone.scene_io import read_json


def check_run(folder):
    summary = read_json(folder / "summary.json")
    if "error" in summary:
        return {"run": folder.name, "error": summary["error"]}
    scene = read_json(folder / "scene.json")
    trace = read_csv_rows(folder / "trace.csv")
    t = column(trace, "sim_time")
    step = float(np.median(np.diff(t)))
    walk_xy = np.column_stack([column(trace, "person_x"), column(trace, "person_y")])
    field_xy = np.column_stack([column(trace, "person_field_x"), column(trace, "person_field_y")])
    node_xy = np.column_stack([column(trace, "person_node_x"), column(trace, "person_node_y")])
    speeds = np.linalg.norm(np.diff(walk_xy, axis=0), axis=1) / np.diff(t)
    result = {
        "run": folder.name,
        "seed": scene["seed"],
        "walk": f"{scene['walk_speed_mps']:.2f} m/s, {len(scene['walk']['waypoints'])} waypoints, "
                f"attempt {scene['walk']['attempts']}",
        "steps": len(trace),
        "sim_s": round(float(t[-1]), 3),
        "wall_s": summary["wall_clock_s"],
        "step_s": step,
        "max_walk_speed": round(float(speeds.max()), 4),
        # The field is read back right after setting it; the node position is Webots' own.
        "max_field_minus_walk_m": float(np.abs(field_xy - walk_xy).max()),
        "max_node_minus_walk_same_step_m": float(np.abs(node_xy - walk_xy).max()),
        "max_node_minus_walk_previous_step_m": float(np.abs(node_xy[1:] - walk_xy[:-1]).max()),
    }
    # The probe's drone is parked on the ground: its numbers only show the plumbing works.
    for who, label in (("drone", "parked_drone"), ("follower", "ideal_follower")):
        sees = column(trace, f"{who}_sees").astype(bool)
        margin = column(trace, f"{who}_margin")
        clear = np.abs(margin) > 1e-6
        result[f"{label}_hidden_fraction"] = round(float(1 - sees.mean()), 3)
        result[f"{label}_longest_hidden_s"] = round(longest_true_stretch(~sees, t), 3)
        result[f"{label}_sign_mismatches"] = int(np.sum((margin[clear] > 0) != sees[clear]))
    received = read_csv_rows(folder / "controller.csv") if (folder / "controller.csv").exists() else []
    result["messages_sent"] = len(trace)
    result["messages_logged_by_controller"] = len(received)
    if received:
        sent_time = column(received, "sent")
        gaps = np.round(np.diff(sent_time), 3)
        # Delay = when the controller read it minus when the supervisor wrote it (both Webots time).
        offsets = column(received, "controller_time") - sent_time
        result["sent_time_gaps"] = sorted({float(g) for g in gaps})
        result["delivery_delay_s"] = [round(float(offsets.min()), 3), round(float(offsets.max()), 3)]
        sent = {row["webots_time"]: row for row in trace}
        same = 0
        for row in received:
            match = sent.get(f"{float(row['sent']):.3f}")
            same += match is not None and int(match["drone_sees"]) == int(row["seen"])
        result["received_seen_flag_matches_sent"] = f"{same}/{len(received)}"
    return result


def main():
    out_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("results/tracking/probe_v2")
    for folder in sorted((out_dir / "runs").glob("run_*")):
        if not (folder / "summary.json").exists():
            print(folder.name, "no summary.json (not finished)")
            continue
        for key, value in check_run(folder).items():
            print(f"  {key}: {value}")
        print()


if __name__ == "__main__":
    main()
