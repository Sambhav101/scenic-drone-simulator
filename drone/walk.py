"""Random walks for the person the drone follows.

A walk is a polyline of waypoints walked at constant speed. It is a pure
function of (buildings, drone start, speed, seed), so the same scene always
gives the same walk, and reachability can later use exactly the walk that was
flown.

Rules a walk must meet (DESIGN.md):
  - it starts a few metres from the drone's start point,
  - every point stays at least 1 m (horizontally) from every building and
    inside the block,
  - an ideal follower loses sight at least once: a point that stays exactly
    6 m behind the person along their path, at the 8 m follow height, has a
    building between it and the person at some moment. Without this there
    would be nothing to lose sight behind.
"""

import math

import numpy as np

from drone.follow_planner import default_follow_settings
from drone.geometry import footprint_corners, horizontal_clearance, horizontal_distance, segment_hits_box


class WalkNotFound(Exception):
    """No walk met the rules within the allowed number of attempts."""


def default_walk_settings():
    follow = default_follow_settings()
    return {
        "duration_s": 60.0,
        # DESIGN CHOICE (report): at least 1 m from buildings.
        "clearance_m": 1.0,
        "block_half_m": 50.0,       # the block is 100 m x 100 m, centred on the origin
        "edge_margin_m": 2.0,       # keep 2 m inside the block edge
        # DESIGN CHOICE: legs of 8-25 m with turns of up to 120 degrees give walks
        # that wander between buildings without doubling straight back.
        "leg_length_m": (8.0, 25.0),
        "max_turn_deg": 120.0,
        # DESIGN CHOICE: half of the moves walk around a building corner: along one
        # face, round the corner, along the next face, 1-2 m from the walls
        # (clearance + 0-1 m). Measured with the ideal follower: from 6 m behind,
        # a corner hides the person only if it is passed closer than about 1.5 m,
        # and random legs in a six-building block almost never do that (0 of 200
        # walks in flight 7's city), so nearly every walk would be rejected.
        "corner_move_probability": 0.5,
        "corner_offset_m": (0.0, 1.0),
        "face_run_m": (3.0, 10.0),      # how far along each face, capped at the face length
        "start_distance_m": 6.0,    # from the drone's start point (the follow distance)
        "eye_height_m": 1.0,        # the point the drone must see
        # The ideal follower used to accept a walk: same distance and height as the controller.
        "follow_distance_m": follow["follow_distance_m"],
        "follow_height_m": follow["follow_height_m"],
        "sight_check_step_s": 0.25,
        "tries_per_leg": 30,
        "max_attempts": 200,
    }


class Walk:
    """Constant-speed walk along waypoints [(x, y), ...]."""

    def __init__(self, waypoints, speed, attempts=1):
        self.waypoints = np.asarray(waypoints, dtype=float)
        self.speed = float(speed)
        self.attempts = attempts
        legs = np.linalg.norm(np.diff(self.waypoints, axis=0), axis=1)
        self.cumulative = np.concatenate([[0.0], np.cumsum(legs)])
        self.duration = self.cumulative[-1] / self.speed

    def distance_walked(self, t):
        return min(max(t, 0.0), self.duration) * self.speed

    def position(self, t):
        """(x, y) at time t; before 0 the start, after the end the last point."""
        distance = self.distance_walked(t)
        return np.array([np.interp(distance, self.cumulative, self.waypoints[:, axis]) for axis in (0, 1)])

    def heading(self, t):
        """Direction of the leg being walked at time t (the last leg after the end)."""
        index = int(np.searchsorted(self.cumulative, self.distance_walked(t), side="right")) - 1
        index = min(index, len(self.waypoints) - 2)
        dx, dy = self.waypoints[index + 1] - self.waypoints[index]
        return math.atan2(dy, dx)

    def to_dict(self):
        return {"waypoints": self.waypoints.tolist(), "speed_mps": self.speed,
                "duration_s": self.duration, "attempts": self.attempts}


def inside_block(point, settings):
    limit = settings["block_half_m"] - settings["edge_margin_m"]
    return abs(point[0]) <= limit and abs(point[1]) <= limit


def point_is_free(point, boxes, settings):
    return inside_block(point, settings) and all(
        horizontal_distance(point, box) >= settings["clearance_m"] for box in boxes)


def leg_is_free(p, q, boxes, settings):
    return inside_block(q, settings) and all(
        horizontal_clearance(p, q, box) >= settings["clearance_m"] for box in boxes)


def ideal_follower_loses_sight(walk, boxes, settings):
    """True if a follower kept exactly follow_distance_m behind along the path loses sight once."""
    lag = settings["follow_distance_m"] / walk.speed
    for t in np.arange(lag, walk.duration + 1e-9, settings["sight_check_step_s"]):
        eye = (*walk.position(t), settings["eye_height_m"])
        follower = (*walk.position(t - lag), settings["follow_height_m"])
        if any(segment_hits_box(follower, eye, box) for box in boxes):
            return True
    return False


def corner_route(box, rng, settings):
    """Three points that walk along one face of the box, round a corner and along the next face.

    In the box's own frame, with corner K and unit vectors u, v pointing from K along the
    two faces: P1 = K + a u - c v (beside the first face), P2 = K - c u - c v (diagonally off
    the corner), P3 = K - c u + b v (beside the second face); c is the distance from the walls.
    """
    half = np.asarray(box["size"][:2], dtype=float) / 2
    sx, sy = rng.choice([-1.0, 1.0], size=2)
    corner = np.array([sx * half[0], sy * half[1]])
    faces = [(np.array([-sx, 0.0]), 2 * half[0]), (np.array([0.0, -sy]), 2 * half[1])]
    if rng.random() < 0.5:
        faces.reverse()
    (u, u_length), (v, v_length) = faces
    c = settings["clearance_m"] + rng.uniform(*settings["corner_offset_m"])
    a = min(rng.uniform(*settings["face_run_m"]), u_length)
    b = min(rng.uniform(*settings["face_run_m"]), v_length)
    local = [corner + a * u - c * v, corner - c * u - c * v, corner - c * u + b * v]
    cos_yaw, sin_yaw = math.cos(box["yaw"]), math.sin(box["yaw"])
    rotation = np.array([[cos_yaw, -sin_yaw], [sin_yaw, cos_yaw]])
    centre = np.asarray(box["centre"][:2], dtype=float)
    return [rotation @ point + centre for point in local]


def random_leg(position, heading, rng, settings):
    """End point of one straight leg with a random turn and length."""
    new_heading = heading + rng.uniform(-1, 1) * math.radians(settings["max_turn_deg"])
    length = rng.uniform(*settings["leg_length_m"])
    return position + length * np.array([math.cos(new_heading), math.sin(new_heading)])


def try_walk(boxes, drone_start, speed, rng, settings):
    """One attempt; returns the waypoints or None."""
    angle = rng.uniform(-math.pi, math.pi)
    start = np.asarray(drone_start[:2], dtype=float) + settings["start_distance_m"] * np.array(
        [math.cos(angle), math.sin(angle)])
    if not point_is_free(start, boxes, settings):
        return None
    waypoints, heading = [start], rng.uniform(-math.pi, math.pi)
    remaining = speed * settings["duration_s"]
    while remaining > 1e-9:
        for _ in range(settings["tries_per_leg"]):
            if boxes and rng.random() < settings["corner_move_probability"]:
                targets = corner_route(boxes[rng.integers(len(boxes))], rng, settings)
            else:
                targets = [random_leg(waypoints[-1], heading, rng, settings)]
            route = [waypoints[-1]] + targets
            if all(leg_is_free(p, q, boxes, settings) for p, q in zip(route, route[1:])):
                break
        else:
            return None
        for p, q in zip(route, route[1:]):
            length = float(np.linalg.norm(q - p))
            if length < 1e-9:
                continue
            step = min(length, remaining)
            waypoints.append(p + (q - p) * (step / length))
            heading = math.atan2(q[1] - p[1], q[0] - p[0])
            remaining -= step
            if remaining <= 1e-9:
                break
    return waypoints


def generate_walk(boxes, drone_start, speed, seed, settings=None):
    """The first walk (attempt 0, 1, ...) that meets all rules. Raises WalkNotFound."""
    settings = settings or default_walk_settings()
    for attempt in range(settings["max_attempts"]):
        rng = np.random.default_rng([seed, attempt])
        waypoints = try_walk(boxes, drone_start, speed, rng, settings)
        if waypoints is None:
            continue
        walk = Walk(waypoints, speed, attempts=attempt + 1)
        if ideal_follower_loses_sight(walk, boxes, settings):
            return walk
    raise WalkNotFound(f"no walk after {settings['max_attempts']} attempts (seed {seed})")
