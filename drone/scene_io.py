"""Turn a sampled Scenic scene into plain data (dicts / JSON) and back.

Used by the supervisor (to save scene.json and to give the flight log the
obstacle boxes) and by offline checks.
"""

import json
import random
import time

import numpy


def seed_everything(seed):
    """Seed both random generators Scenic uses, the same way the vacuum example does."""
    random.seed(seed)
    numpy.random.seed(seed)


def sample_scene(scenario, seed, max_iterations):
    """Sample one scene with a fixed seed.

    Returns (scene, number of rejection-sampling tries, wall-clock seconds).
    """
    seed_everything(seed)
    started = time.time()
    scene, iterations = scenario.generate(maxIterations=max_iterations)
    return scene, iterations, time.time() - started


def vector_to_list(vector):
    """Scenic vector (or any 3 numbers) -> list of 3 plain floats."""
    return [float(vector[0]), float(vector[1]), float(vector[2])]


def object_to_box(name, scenic_object):
    """Describe a Scenic box object in the format drone/geometry.py expects.

    Scenic: width is the size along the object's own x axis, length along its
    own y axis, height along z; yaw is counter-clockwise about z.
    """
    orientation = scenic_object.orientation
    # Buildings never lean. If one ever did, the yaw-only box model would be wrong.
    if abs(orientation.pitch) > 1e-9 or abs(orientation.roll) > 1e-9:
        raise ValueError(f"{name} is tilted (pitch/roll not 0); the box model needs upright boxes")
    return {
        "name": name,
        "centre": vector_to_list(scenic_object.position),
        "size": [float(scenic_object.width), float(scenic_object.length), float(scenic_object.height)],
        "yaw": float(orientation.yaw),
    }


def scene_to_dict(scene):
    """Collect everything about a sampled scene that later stages need.

    Obstacles are all objects Scenic creates in Webots itself (webotsAdhoc):
    the buildings and the balcony slab. They are named by their Scenic class
    plus a running number, e.g. building_0, building_1, balcony_0.
    """
    obstacles = []
    counts = {}
    for scenic_object in scene.objects:
        if getattr(scenic_object, "webotsAdhoc", None) is None:
            continue
        kind = type(scenic_object).__name__.lower()
        index = counts.get(kind, 0)
        counts[kind] = index + 1
        obstacles.append(object_to_box(f"{kind}_{index}", scenic_object))

    drone = scene.egoObject
    result = {
        "obstacles": obstacles,
        "drone_start": {
            "position": vector_to_list(drone.position),
            "yaw": float(drone.orientation.yaw),
        },
    }
    goal = scene.params.get("goalPosition")
    if goal is not None:
        result["goal"] = vector_to_list(goal)
    custom_data = getattr(drone, "customData", None)
    if custom_data:
        result["message_to_controller"] = custom_data
    return result


def write_json(path, data):
    """Write JSON to a temporary file first, then rename, so a file is never half-written."""
    temporary = path.with_name(path.name + ".tmp")
    with open(temporary, "w") as handle:
        json.dump(data, handle, indent=2)
        handle.write("\n")
    temporary.replace(path)


def read_json(path):
    with open(path) as handle:
        return json.load(handle)
