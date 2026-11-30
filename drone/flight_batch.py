"""Fly one delivery per sampled scene and log it (job mode "flights").

Each time the supervisor controller starts it flies the first flight that
has no summary.json yet, then reloads the world (which restarts the
controller for the next flight). When every flight is done it quits Webots.
Because finished flights are skipped, an interrupted batch can simply be
started again.

Files per flight, in <out_dir>/flights/flight_NNN/:
    scene.json    the sampled scene (obstacle boxes, goal, drone start, seed, params)
    trace.csv     one row per simulation step (see drone/flight_log.py)
    summary.json  end-of-flight facts; written last, so it marks the flight as done
                  (a crashed flight gets all three files too)
<out_dir>/flights.csv has one row per finished flight (rebuilt from the summaries).

Optional job keys:
    "only_flights": [3, 17]   fly just these flight numbers (seed is still base_seed + number)
    "video": {...}            also save picture frames in flight_NNN/frames/ (drone/video.py);
                              Webots must then be started with rendering on
"""

import csv
import time

from drone.batch import CallbackSlot, numbered_folder, run_next, sample_job_scene, simulate
from drone.flight_log import FlightRecorder, default_flight_limits
from drone.looks import add_obstacle_looks
from drone.scene_io import read_json, scene_to_dict, write_json
from drone.video import with_video


def flight_folder(out_root, index):
    return numbered_folder(out_root, "flight", index)


def flights_csv_columns():
    return ["flight", "seed", "num_buildings", "route_mode", "arrived", "touched", "crashed",
            "min_dist_obstacle_m", "min_dist_obstacle_name", "min_dist_goal_m", "sim_duration_s",
            "wall_clock_s", "end_reason", "crash_rule", "arrival_time_s", "touch_time_s",
            "touched_obstacle", "touch_steps", "within_airframe_radius", "sampling_iterations"]


def rebuild_flights_csv(out_root):
    """Write flights.csv from all summary.json files (so it can never get out of step with them)."""
    columns = flights_csv_columns()
    rows = []
    for summary_path in sorted((out_root / "flights").glob("flight_*/summary.json")):
        summary = read_json(summary_path)
        rows.append([summary.get(column, "") for column in columns])
    temporary = out_root / "flights.csv.tmp"
    with open(temporary, "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(columns)
        writer.writerows(rows)
    temporary.replace(out_root / "flights.csv")


def fly_one(supervisor, job, project_root, index):
    """Sample the scene for flight number `index`, fly it, write its three files."""
    wall_start = time.time()
    out_root = project_root / job["out_dir"]
    folder = flight_folder(out_root, index)
    folder.mkdir(parents=True, exist_ok=True)
    limits = default_flight_limits()
    limits.update(job.get("limits", {}))

    slot = CallbackSlot()
    scene, seed, scene_params, iterations, sampling_seconds = sample_job_scene(job, project_root, index, slot)

    scene_data = scene_to_dict(scene)
    scene_data.update({
        "flight": index,
        "seed": seed,
        "scenario": job["scenario"],
        "params": scene_params,
        "route_mode": scene.params["routeMode"],
        "limits": limits,
        "sampling_iterations": iterations,
        "sampling_seconds": sampling_seconds,
    })
    write_json(folder / "scene.json", scene_data)

    drone = scene.egoObject

    def build_stepper():
        # Called on the first simulation step, when the drone's Webots node exists.
        add_obstacle_looks(supervisor, scene_data["obstacles"])   # picture only
        recorder = FlightRecorder(
            supervisor, drone.webotsObject, scene_data["obstacles"], scene_data["goal"],
            limits, folder / "trace.csv")
        return with_video(supervisor, job, [drone.webotsObject], recorder, folder)

    slot.factory = build_stepper

    # One Scenic step = one Webots physics step = one control step of the autopilot.
    simulate(supervisor, scene)

    slot.stepper.close()
    summary = slot.stepper.summary()
    summary.update({
        "flight": index,
        "seed": seed,
        "num_buildings": sum(1 for box in scene_data["obstacles"] if box["name"].startswith("building")),
        "route_mode": scene.params["routeMode"],
        "sampling_iterations": iterations,
        "wall_clock_s": round(time.time() - wall_start, 2),
    })
    write_json(folder / "summary.json", summary)


def run_next_flight(supervisor, job, project_root):
    out_root = project_root / job["out_dir"]
    run_next(supervisor, out_root, "flight", job.get("only_flights", range(job["num_flights"])),
             lambda index: fly_one(supervisor, job, project_root, index),
             after_each=lambda: rebuild_flights_csv(out_root))
