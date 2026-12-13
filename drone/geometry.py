"""Distances between a point and box-shaped obstacles.

Every obstacle (building or balcony slab) is a box described by a dict:

    {"name": "building_0",
     "centre": [x, y, z],      # metres, world frame (x east, y north, z up)
     "size": [sx, sy, sz],     # full side lengths along the box's own x, y, z axes
     "yaw": angle}             # radians, counter-clockwise about the world z axis

A box only ever turns about the vertical axis (buildings do not lean), so one
angle is enough to describe its orientation.

Plain Python (no numpy) so each line can be checked by hand.
"""

import math


def world_to_box_frame(point, box):
    """Express a world point in the box's own frame (origin = box centre)."""
    dx = point[0] - box["centre"][0]
    dy = point[1] - box["centre"][1]
    dz = point[2] - box["centre"][2]
    # Undo the box's yaw: rotate the offset by -yaw about z.
    cos_yaw = math.cos(box["yaw"])
    sin_yaw = math.sin(box["yaw"])
    local_x = cos_yaw * dx + sin_yaw * dy
    local_y = -sin_yaw * dx + cos_yaw * dy
    return (local_x, local_y, dz)


def box_frame_to_world(local_xy, box):
    """A ground-plan point (x, y) given in the box's own frame, in world coordinates (inverse of
    world_to_box_frame in x, y)."""
    cos_yaw, sin_yaw = math.cos(box["yaw"]), math.sin(box["yaw"])
    x, y = local_xy
    return (cos_yaw * x - sin_yaw * y + box["centre"][0], sin_yaw * x + cos_yaw * y + box["centre"][1])


def closest_point_on_box(point, box):
    """The point of the solid box nearest to `point` (the point itself if inside), in world coordinates."""
    local = world_to_box_frame(point, box)
    clamped = [min(max(value, -size / 2), size / 2) for value, size in zip(local, box["size"])]
    return (*box_frame_to_world(clamped[:2], box), box["centre"][2] + clamped[2])


def point_to_box_distance(point, box):
    """Exact shortest distance from a point to the surface of a solid box.

    In the box's own frame the box is |x| <= sx/2, |y| <= sy/2, |z| <= sz/2.
    Per axis, the amount by which the point sticks out past the face is
    max(|coordinate| - half_size, 0). The distance is the length of that
    "overshoot" vector. A point inside the box (or on its surface) gets 0.

    DESIGN CHOICE: points inside a box return 0, not a negative depth. A drone
    centre can only get inside a building after it has already touched it, and
    "0 = touching or worse" is all the safety rule needs.
    """
    local = world_to_box_frame(point, box)
    over_x = max(abs(local[0]) - box["size"][0] / 2, 0.0)
    over_y = max(abs(local[1]) - box["size"][1] / 2, 0.0)
    over_z = max(abs(local[2]) - box["size"][2] / 2, 0.0)
    return math.sqrt(over_x * over_x + over_y * over_y + over_z * over_z)


def footprint_corners(box):
    """The 4 ground-plan corners (x, y) of a box, in order around the footprint."""
    half_x, half_y = box["size"][0] / 2, box["size"][1] / 2
    cos_yaw, sin_yaw = math.cos(box["yaw"]), math.sin(box["yaw"])
    cx, cy = box["centre"][0], box["centre"][1]
    local = [(-half_x, -half_y), (half_x, -half_y), (half_x, half_y), (-half_x, half_y)]
    return [(cx + cos_yaw * u - sin_yaw * v, cy + sin_yaw * u + cos_yaw * v) for u, v in local]


def box_corners(box):
    """The 8 corners (x, y, z) of a box: the footprint at the bottom, then at the top."""
    bottom = box["centre"][2] - box["size"][2] / 2
    top = box["centre"][2] + box["size"][2] / 2
    return [(x, y, z) for z in (bottom, top) for x, y in footprint_corners(box)]


# DESIGN CHOICE: a Webots contact point counts as "on a box" if it is within 5 cm of it.
# Contact points on the ground (take-off) are farther than that from any building.
CONTACT_TOLERANCE_M = 0.05


def touched_obstacle(contact_points, boxes, tolerance=CONTACT_TOLERANCE_M):
    """Name of a box that one of the contact points (x, y, z) lies on (within tolerance), or None.

    Webots reports contact points of the drone and all its parts; points on the
    ground are far from every building, so only touches on a box count.
    """
    for point in contact_points:
        distance, name = nearest_obstacle(point, boxes)
        if distance <= tolerance:
            return name
    return None


def nearest_obstacle(point, boxes):
    """Return (distance, name) of the box whose surface is closest to the point.

    With an empty list of boxes it returns (infinity, "none").
    """
    best_distance = math.inf
    best_name = "none"
    for box in boxes:
        distance = point_to_box_distance(point, box)
        if distance < best_distance:
            best_distance = distance
            best_name = box["name"]
    return best_distance, best_name


def distance_between_points(a, b):
    """Straight-line distance between two 3D points."""
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


def segment_box_entry(a, b, box):
    """Fraction (0..1) along the segment a-b at which it first touches the solid box (0 if a is inside),
    or None if it misses the box (slab method)."""
    start = world_to_box_frame(a, box)
    end = world_to_box_frame(b, box)
    t_low, t_high = 0.0, 1.0
    for axis in range(3):
        half = box["size"][axis] / 2
        direction = end[axis] - start[axis]
        if abs(direction) < 1e-12:
            if abs(start[axis]) > half:
                return None
            continue
        t1 = (-half - start[axis]) / direction
        t2 = (half - start[axis]) / direction
        t_low = max(t_low, min(t1, t2))
        t_high = min(t_high, max(t1, t2))
        if t_low > t_high:
            return None
    return t_low


def segment_hits_box(a, b, box):
    """True if the segment a-b touches or crosses the solid box."""
    return segment_box_entry(a, b, box) is not None


def horizontal_distance(point, box):
    """Horizontal distance from (x, y) to a box's footprint (0 inside)."""
    return point_to_box_distance((point[0], point[1], box["centre"][2]), box)


def horizontal_clearance(p, q, box):
    """Smallest horizontal distance between the segment p-q (x, y) and a box's footprint.

    Two disjoint convex shapes in a plane are closest at an end of the segment or at a
    corner of the footprint, so those are the only candidates.
    """
    z = box["centre"][2]
    if segment_hits_box((p[0], p[1], z), (q[0], q[1], z), box):
        return 0.0
    dx, dy = q[0] - p[0], q[1] - p[1]
    length_sq = dx * dx + dy * dy

    def corner_to_segment(corner):
        t = 0.0 if length_sq == 0 else min(max(((corner[0] - p[0]) * dx + (corner[1] - p[1]) * dy) / length_sq, 0.0), 1.0)
        return math.hypot(p[0] + t * dx - corner[0], p[1] + t * dy - corner[1])

    return min(horizontal_distance(p, box), horizontal_distance(q, box),
               *(corner_to_segment(corner) for corner in footprint_corners(box)))
