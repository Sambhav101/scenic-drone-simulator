"""Run tracking scenes one per world load (job mode "tracking"), using drone/batch.py.

The drone's controller is a scenario parameter: "follow_controller" (flies and follows)
or "tracking_probe" (sits on the ground and only logs its messages).

Files per run, in <out_dir>/runs/run_NNN/:
    scene.json              the sampled scene, plus the walk and all settings
    controller_input.json   what the controller is given once: the building map and its settings
    trace.csv               one row per simulation step (drone/tracking_log.py)
    controller.csv          the controller's own log, one row per step
    summary.json            written last; marks the run as done

Seeds: run number k gets seed base_seed + k. A job may instead list "groups", each with its
own num_runs, base_seed and params; runs are numbered through the groups in order, and a run's
seed is its group's base_seed + its number within the group. The baseline uses this to hold the
"city" and "road" layouts of tracking_city.scenic in one batch.

The walk's route follows the scene's layout: "city" and "grid" -> random walk, "road" -> through the road.
A scenario may also set the parameter walkStyle (tracking_city_grid.scenic): it chooses the walk's style.

Optional job keys:
    "only_runs": [9, 15]    run just these run numbers
    "video": {...}          also save picture frames in run_NNN/frames/ (drone/video.py), camera
                            on the middle of the drone and the person; Webots needs rendering on
"""

import time

from drone.batch import CallbackSlot, numbered_folder, run_next, sample_job_scene, simulate
from drone.follow_planner import default_follow_settings
from drone.city_grid import WALK_SETTINGS as GRID_WALK_SETTINGS, ground_slabs
from drone.looks import add_ground_looks, add_obstacle_looks
from drone.scene_io import scene_to_dict, write_json
from drone.tracking_log import TrackingRecorder
from drone.video import with_video
from drone.walk import WalkNotFound, default_walk_settings, generate_walk


def add_person(supervisor):
    """Add the walking person (Webots' Pedestrian model, no controller) to the running world.

    DESIGN CHOICE: added at run time, so the tracking study uses the same world file
    (city.wbt) as everything else; the supervisor moves the node every step.
    """
    supervisor.getRoot().getField("children").importMFNodeFromString(
        -1, 'DEF PERSON Pedestrian { translation 0 0 1.27 name "person" controller "<none>" }')
    return supervisor.getFromDef("PERSON")


def walk_look_points(walk, eye_height, follow_height):
    """Where a far camera should be able to see: the person's eye point and the follow
    height above them, once a second along the walk."""
    return [(*walk.position(t), z) for t in range(int(walk.duration) + 1) for z in (eye_height, follow_height)]


# Walk route (drone/walk.py) for each layout of tracking_city.scenic.
WALK_ROUTE = {"city": "random", "road": "alley", "grid": "random"}
# Walk settings a layout needs (the grid city is 160 m across, the walk's default block is 100 m).
LAYOUT_WALK_SETTINGS = {"grid": GRID_WALK_SETTINGS}


def group_job(job, index):
    """(the job as seen by run `index`, the run's number within its group).

    Without "groups" the job is one group. With groups, the returned job carries the group's
    base_seed and params, so sample_job_scene gives seed = group base_seed + number in group.
    """
    if "groups" not in job:
        return job, index
    first = 0
    for group in job["groups"]:
        if index < first + group["num_runs"]:
            return {**job, "base_seed": group["base_seed"], "params": group["params"]}, index - first
        first += group["num_runs"]
    raise IndexError(f"run {index} is past the last group")


def job_run_count(job):
    return sum(group["num_runs"] for group in job["groups"]) if "groups" in job else job["num_runs"]


def run_one(supervisor, job, project_root, index):
    wall_start = time.time()
    folder = numbered_folder(project_root / job["out_dir"], "run", index)
    folder.mkdir(parents=True, exist_ok=True)
    slot = CallbackSlot()
    run_job, number_in_group = group_job(job, index)
    scene, seed, scene_params, iterations, sampling_seconds = sample_job_scene(run_job, project_root,
                                                                               number_in_group, slot)
    scene_data = scene_to_dict(scene)
    boxes = scene_data["obstacles"]
    speed, walk_seed = float(scene.params["walkSpeed"]), int(scene.params["walkSeed"])
    # The follow settings are the one source of the follow distance and height: the walk's
    # ideal follower and the recorder take them from here.
    follow_settings = {**default_follow_settings(), **job.get("follow", {})}
    layout = scene.params.get("layout", "city")
    walk_settings = {**default_walk_settings(), "follow_distance_m": follow_settings["follow_distance_m"],
                     "follow_height_m": follow_settings["follow_height_m"], **LAYOUT_WALK_SETTINGS.get(layout, {}),
                     **job.get("walk", {}), "route": WALK_ROUTE[layout]}
    if "walkStyle" in scene.params:          # a scenario-drawn style wins over the job's
        walk_settings["style"] = scene.params["walkStyle"]
    scene_data.update({"run": index, "seed": seed, "scenario": job["scenario"], "params": scene_params,
                       "walk_speed_mps": speed, "walk_seed": walk_seed, "walk_settings": walk_settings,
                       "follow_settings": follow_settings, "control": job.get("control", {}),
                       "sampling_iterations": iterations, "sampling_seconds": sampling_seconds})
    city = scene.params.get("cityLayout")
    if city is not None:
        scene_data["city"] = city
    try:
        walk = generate_walk(boxes, scene_data["drone_start"]["position"], speed, walk_seed, walk_settings)
    except WalkNotFound as error:
        write_json(folder / "scene.json", {**scene_data, "walk_error": str(error)})
        write_json(folder / "summary.json", {"run": index, "seed": seed, "error": str(error)})
        return
    scene_data["walk"] = walk.to_dict()
    write_json(folder / "scene.json", scene_data)
    write_json(folder / "controller_input.json", {"buildings": boxes, "follow_settings": follow_settings,
                                                  "control": job.get("control", {})})

    drone = scene.egoObject

    def build_recorder():
        # Called on the first simulation step, when the drone's Webots node exists.
        add_obstacle_looks(supervisor, boxes)
        if city is not None:
            add_ground_looks(supervisor, ground_slabs(city))
        person = add_person(supervisor)
        recorder = TrackingRecorder(supervisor, drone.webotsObject, person, boxes, walk,
                                    walk_settings, follow_settings, folder / "trace.csv", folder)
        return with_video(supervisor, job, [drone.webotsObject, person], recorder, folder, boxes,
                          walk_look_points(walk, walk_settings["eye_height_m"], follow_settings["follow_height_m"]))

    slot.factory = build_recorder
    simulate(supervisor, scene)
    slot.stepper.close()
    summary = slot.stepper.summary()
    summary.update({"run": index, "seed": seed, "wall_clock_s": round(time.time() - wall_start, 2)})
    write_json(folder / "summary.json", summary)


def run_next_tracking(supervisor, job, project_root):
    run_next(supervisor, project_root / job["out_dir"], "run", job.get("only_runs", range(job_run_count(job))),
             lambda index: run_one(supervisor, job, project_root, index))
