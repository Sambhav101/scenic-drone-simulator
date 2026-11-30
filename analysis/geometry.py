"""Box geometry needed for drawing scenes and for grouping failures.

The distances used for SCORING come from the logged trace (computed during
the flight by drone/geometry.py). This file only draws boxes and answers
"which building carries the balcony".
"""

import math

import numpy as np

from drone.geometry import footprint_corners as drone_footprint_corners


def footprint_corners(box):
    """The 4 ground-plan corners (x, y) of a box from scene.json, in order around it, as an array.

    One definition for the whole project: drone.geometry.footprint_corners. Checked against
    the data: balcony centre = building centre + R(yaw) * (width/2 + 1, 0).
    """
    return np.array(drone_footprint_corners(box))


def box_faces(box):
    """The 6 faces of a box as lists of 3D corner points (for 3D drawing)."""
    corners = footprint_corners(box)
    z_low = box["centre"][2] - box["size"][2] / 2
    z_high = box["centre"][2] + box["size"][2] / 2
    bottom = [(x, y, z_low) for x, y in corners]
    top = [(x, y, z_high) for x, y in corners]
    sides = [[bottom[i], bottom[(i + 1) % 4], top[(i + 1) % 4], top[i]] for i in range(4)]
    return [bottom, top] + sides


def horizontal_distance_to_footprint(point_xy, box):
    """Ground-plan distance from a point to a box's footprint (0 if inside)."""
    dx, dy = point_xy[0] - box["centre"][0], point_xy[1] - box["centre"][1]
    c, s = math.cos(box["yaw"]), math.sin(box["yaw"])
    u, v = c * dx + s * dy, -s * dx + c * dy
    out_u = max(abs(u) - box["size"][0] / 2, 0)
    out_v = max(abs(v) - box["size"][1] / 2, 0)
    return math.hypot(out_u, out_v)


def delivery_building_name(scene):
    """Name of the building the balcony hangs on: the one nearest the balcony."""
    balcony = [b for b in scene["obstacles"] if b["name"].startswith("balcony")][0]
    buildings = [b for b in scene["obstacles"] if b["name"].startswith("building")]
    centre = balcony["centre"][:2]
    return min(buildings, key=lambda b: horizontal_distance_to_footprint(centre, b))["name"]


def sideways_stray(trace, scene):
    """Largest ground-plan distance of the flown path from the start-to-goal line [m]."""
    start = np.array(scene["drone_start"]["position"][:2])
    goal = np.array(scene["goal"][:2])
    along = (goal - start) / np.linalg.norm(goal - start)
    dx, dy = trace["x"] - start[0], trace["y"] - start[1]
    return float(np.max(np.abs(dx * along[1] - dy * along[0])))
