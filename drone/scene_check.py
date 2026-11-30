"""Checkpoint 3: does Webots really contain what Scenic sampled?

Run by the supervisor controller with a job of mode "scene_check". It
samples one scene, lets Scenic create it in Webots, then asks Webots (not
Scenic) where every node is and how big it is, and writes the comparison to
files. Optionally saves a screenshot and logs the drone's height for a few
seconds (used for the "is the box solid?" drop test).
"""

import csv
import math

import scenic
import trimesh
from scenic.simulators.webots import WebotsSimulator

from drone.batch import CallbackSlot
from drone.geometry import nearest_obstacle
from drone.looks import add_obstacle_looks
from drone.scene_io import sample_scene, scene_to_dict, write_json


def yaw_from_rotation_matrix(matrix):
    """Yaw (rotation about z) of a Webots 3x3 rotation matrix given as 9 numbers, row by row."""
    return math.atan2(matrix[3], matrix[0])


def angle_difference(a, b):
    """Smallest signed difference between two angles, in radians."""
    return (a - b + math.pi) % (2 * math.pi) - math.pi


def read_back_node(node):
    """Ask Webots about one node: where it is, how it is turned, and (for Scenic-made boxes) its mesh size."""
    info = {
        "webots_type": node.getTypeName(),
        "position": list(node.getPosition()),
        "yaw": yaw_from_rotation_matrix(node.getOrientation()),
        "rotation_matrix": list(node.getOrientation()),
    }
    url_field = node.getField("url")
    if url_field is not None and node.getTypeName().startswith("ScenicObject"):
        # The box Webots shows and collides with is the mesh file named in the node's url field.
        mesh_path = url_field.getMFString(0)
        mesh = trimesh.load(mesh_path, force="mesh")
        info["mesh_file"] = mesh_path
        info["mesh_size"] = [float(side) for side in mesh.extents]
        info["mesh_centre_offset"] = [float(value) for value in mesh.bounds.mean(axis=0)]
    return info


def compare_with_scenic(scene, scene_data):
    """Read every scene object back from Webots and list the differences from Scenic's values."""
    rows = []
    obstacle_index = 0
    for scenic_object in scene.objects:
        node = scenic_object.webotsObject
        webots = read_back_node(node)
        if scenic_object.webotsAdhoc is not None:
            expected = scene_data["obstacles"][obstacle_index]
            obstacle_index += 1
            name = expected["name"]
            expected_position = expected["centre"]
            expected_yaw = expected["yaw"]
            expected_size = expected["size"]
        else:
            name = "drone"
            expected_position = scene_data["drone_start"]["position"]
            expected_yaw = scene_data["drone_start"]["yaw"]
            expected_size = None
        row = {
            "name": name,
            "webots_def": scenic_object.webotsName,
            "scenic": {"position": expected_position, "yaw": expected_yaw, "size": expected_size},
            "webots": webots,
            "position_error_m": math.dist(expected_position, webots["position"]),
            "yaw_error_rad": abs(angle_difference(expected_yaw, webots["yaw"])),
        }
        if expected_size is not None and "mesh_size" in webots:
            row["size_error_m"] = max(abs(a - b) for a, b in zip(expected_size, webots["mesh_size"]))
        rows.append(row)
    return rows


class SceneChecker:
    """Called every simulation step during a scene check."""

    def __init__(self, supervisor, scene, scene_data, job, out_dir):
        self.supervisor = supervisor
        self.scene = scene
        self.scene_data = scene_data
        self.job = job
        self.out_dir = out_dir
        self.drone_node = scene.egoObject.webotsObject
        self.drone_node.enableContactPointsTracking(int(supervisor.getBasicTimeStep()), True)
        self.start_time = supervisor.getTime()
        self.calls = 0
        self.trace_file = open(out_dir / "drone_trace.csv", "w", newline="")
        self.writer = csv.writer(self.trace_file)
        self.writer.writerow(["sim_time", "x", "y", "z", "contact_points",
                              "nearest_obstacle_to_contact", "contact_to_obstacle_m"])
        self.last_row = None

    def step(self, simulation):
        self.calls += 1
        sim_time = self.supervisor.getTime() - self.start_time
        if self.calls == 2:
            # After exactly one physics step. (Asked before the first step, Webots
            # still reports the last-created node at the origin: the move Scenic
            # requested has not been applied yet. See PROBLEMS.md.)
            readback = compare_with_scenic(self.scene, self.scene_data)
            write_json(self.out_dir / "readback.json", {
                "world_coordinate_system": simulation.coordinateSystem.system,
                "read_at_sim_time_s": sim_time,
                "max_position_error_m": max(row["position_error_m"] for row in readback),
                "max_yaw_error_rad": max(row["yaw_error_rad"] for row in readback),
                "max_size_error_m": max(row.get("size_error_m", 0.0) for row in readback),
                "objects": readback,
            })
        if self.job.get("screenshot") and self.calls == self.job.get("screenshot_at_step", 30):
            self.supervisor.exportImage(str(self.out_dir / "screenshot.jpg"), 90)

        position = self.drone_node.getPosition()
        contacts = self.drone_node.getContactPoints(True)
        nearest_name, nearest_distance = "", ""
        if contacts:
            distances = [nearest_obstacle(contact.point, self.scene_data["obstacles"]) for contact in contacts]
            nearest_distance, nearest_name = min(distances)
        self.last_row = [round(sim_time, 3), position[0], position[1], position[2],
                         len(contacts), nearest_name, nearest_distance]
        self.writer.writerow(self.last_row)
        return sim_time >= self.job.get("duration_s", 1.0)

    def close(self):
        self.trace_file.close()


def run_scene_check(supervisor, job, project_root):
    out_dir = project_root / job["out_dir"]
    out_dir.mkdir(parents=True, exist_ok=True)

    slot = CallbackSlot()
    params = dict(job.get("params", {}))
    params["stepCallback"] = slot
    scenario = scenic.scenarioFromFile(str(project_root / job["scenario"]), params=params)
    scene, iterations, sampling_seconds = sample_scene(scenario, job["seed"], job.get("max_iterations", 20000))

    scene_data = scene_to_dict(scene)
    scene_data["seed"] = job["seed"]
    scene_data["params"] = job.get("params", {})
    scene_data["sampling_iterations"] = iterations
    scene_data["sampling_seconds"] = sampling_seconds
    write_json(out_dir / "scene.json", scene_data)

    def build_checker():
        add_obstacle_looks(supervisor, scene_data["obstacles"])   # picture only
        return SceneChecker(supervisor, scene, scene_data, job, out_dir)

    slot.factory = build_checker
    simulator = WebotsSimulator(supervisor)
    simulator.simulate(scene, timestep=supervisor.getBasicTimeStep() / 1000, verbosity=0)

    checker = slot.stepper
    checker.close()
    write_json(out_dir / "done.json", {
        "steps": checker.calls,
        "last_drone_row": checker.last_row,
        "last_row_columns": ["sim_time", "x", "y", "z", "contact_points",
                             "nearest_obstacle_to_contact", "contact_to_obstacle_m"],
    })
    supervisor.simulationQuit(0)
