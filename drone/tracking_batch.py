"""Run tracking scenes one per world load (job mode "tracking"), using drone/batch.py.

The drone's controller is a scenario parameter: "follow_controller" (flies and follows)
or "tracking_probe" (sits on the ground and only logs its messages).

Files per run, in <out_dir>/runs/run_NNN/:
    scene.json              the sampled scene, plus the walk and all settings
    controller_input.json   what the controller is given once: the building map and its settings
    trace.csv               one row per simulation step (drone/tracking_log.py)
    controller.csv          the controller's own log, one row per step
    summary.json            written last; marks the run as done

Optional job keys:
    "only_runs": [9, 15]    run just these run numbers (seed is still base_seed + number)
    "video": {...}          also save picture frames in run_NNN/frames/ (drone/video.py), camera
                            on the middle of the drone and the person; Webots needs rendering on
"""

import time

from drone.batch import CallbackSlot, numbered_folder, run_next, sample_job_scene, simulate
from drone.follow_planner import default_follow_settings
from drone.looks import add_obstacle_looks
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


def run_one(supervisor, job, project_root, index):
    wall_start = time.time()
    folder = numbered_folder(project_root / job["out_dir"], "run", index)
    folder.mkdir(parents=True, exist_ok=True)
    slot = CallbackSlot()
    scene, seed, scene_params, iterations, sampling_seconds = sample_job_scene(job, project_root, index, slot)
    scene_data = scene_to_dict(scene)
    boxes = scene_data["obstacles"]
    speed, walk_seed = float(scene.params["walkSpeed"]), int(scene.params["walkSeed"])
    # The follow settings are the one source of the follow distance and height: the walk's
    # ideal follower and the recorder take them from here.
    follow_settings = {**default_follow_settings(), **job.get("follow", {})}
    walk_settings = {**default_walk_settings(), "follow_distance_m": follow_settings["follow_distance_m"],
                     "follow_height_m": follow_settings["follow_height_m"], **job.get("walk", {})}
    scene_data.update({"run": index, "seed": seed, "scenario": job["scenario"], "params": scene_params,
                       "walk_speed_mps": speed, "walk_seed": walk_seed, "walk_settings": walk_settings,
                       "follow_settings": follow_settings, "control": job.get("control", {}),
                       "sampling_iterations": iterations, "sampling_seconds": sampling_seconds})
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
    run_next(supervisor, project_root / job["out_dir"], "run", job.get("only_runs", range(job["num_runs"])),
             lambda index: run_one(supervisor, job, project_root, index))
