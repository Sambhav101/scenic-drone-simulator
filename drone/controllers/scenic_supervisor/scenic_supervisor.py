"""Webots supervisor controller: runs Scenic inside Webots for the drone study.

What to do is described by a small JSON "job" file. Its path comes from the
environment variable DRONE_JOB_FILE (set when launching Webots) or, if that
is not set, from the supervisor's customData field in the world file.

Job modes:
  "scene_check" -> drone/scene_check.py  (checkpoint 3: compare Webots with Scenic)
  "flights"     -> drone/flight_batch.py (fly and log deliveries)
  "tracking"    -> drone/tracking_batch.py (a drone and a walking person)
The table MODES below maps each mode to its function.

Webots does not reliably show a controller's printed output (PROBLEMS.md P6),
so results and errors are written to files.
"""

import importlib
import os
import pathlib
import sys
import traceback

from controller import Supervisor


# Job mode -> (module, function). Every function takes (supervisor, job, project_root) and
# either quits Webots or reloads the world when it is done.
MODES = {
    "scene_check": ("drone.scene_check", "run_scene_check"),
    "flights": ("drone.flight_batch", "run_next_flight"),
    "tracking": ("drone.tracking_batch", "run_next_tracking"),
}


def find_project_root():
    # this file: <root>/drone/controllers/scenic_supervisor/scenic_supervisor.py
    return pathlib.Path(__file__).resolve().parents[3]


def main():
    project_root = find_project_root()
    sys.path.insert(0, str(project_root))   # so "import drone..." works inside Webots
    from drone.scene_io import read_json

    supervisor = Supervisor()
    job_path = os.environ.get("DRONE_JOB_FILE") or supervisor.getCustomData()
    job_path = pathlib.Path(job_path)
    if not job_path.is_absolute():
        job_path = project_root / job_path
    error_path = job_path.with_suffix(".error.txt")

    try:
        job = read_json(job_path)
        if job["mode"] not in MODES:
            raise ValueError(f"unknown job mode {job['mode']!r}")
        module_name, function_name = MODES[job["mode"]]
        getattr(importlib.import_module(module_name), function_name)(supervisor, job, project_root)
    except Exception:
        with open(error_path, "a") as handle:
            handle.write(traceback.format_exc() + "\n")
        supervisor.simulationQuit(1)

    # Keep stepping until Webots closes or reloads the world (it then stops this program).
    while supervisor.step(int(supervisor.getBasicTimeStep())) != -1:
        pass


main()
