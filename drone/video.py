"""Save picture frames of a run, filmed by Webots' 3D view camera (the Viewpoint).

Used only when a job has a "video" section (flights and tracking jobs). The frames
are turned into a video file afterwards with ffmpeg (tools/frames_to_video.sh).

Two camera modes ("camera" in the video settings):
    "chase"  the camera keeps a fixed offset from the middle of the filmed nodes
             (the drone, or the drone and the person), with a fixed viewing direction.
    "fixed"  the camera stands still far away and high up, turns to keep the middle
             of the nodes in the centre of the picture, and zooms out when the nodes
             are far apart (like a broadcast camera). Its position is either given
             ("camera_position") or chosen by choose_camera_position.
"""

import json
import math

from drone.geometry import segment_hits_box


def default_video_settings():
    return {
        # DESIGN CHOICE: one frame every 25 steps = every 1/5 s of flight.
        # Played back at 20 frames per second the video runs at 4x real speed.
        "steps_per_frame": 25,
        "jpeg_quality": 85,
        "camera": "chase",
        # chase: the camera sits 12 m from the drone, looking diagonally down at it
        # (toward north-east, 35 degrees below level), so the drone stays in the
        # middle of the picture and nearby walls are in view.
        "camera_distance_m": 12.0,
        "view_heading_deg": 45.0,    # direction the camera looks, counter-clockwise from east
        "view_pitch_deg": math.degrees(math.asin(1 / math.sqrt(3))),   # below level (35.3: the world file's view)
        # fixed: DESIGN CHOICE: a ring 70 m from the middle of the action, 50 m up (above the
        # tallest building, 40 m), 24 places tried; the picture shows the filmed nodes plus 6 m
        # around them, never narrower than 0.3 rad (a telephoto view) or wider than 1.2 rad.
        "ring_radius_m": 70.0,
        "ring_height_m": 50.0,
        "ring_candidates": 24,
        "frame_margin_m": 6.0,
        "min_field_of_view_rad": 0.3,
        "max_field_of_view_rad": 1.2,
    }


def view_rotation(heading_deg, pitch_deg):
    """Webots Viewpoint orientation (axis x, y, z, angle) and unit viewing direction.

    A Viewpoint looks along its own x axis with z up: turn by the heading about
    the world z axis, then tip down by the pitch.
    """
    heading, pitch = math.radians(heading_deg), math.radians(pitch_deg)
    direction = (math.cos(pitch) * math.cos(heading), math.cos(pitch) * math.sin(heading), -math.sin(pitch))
    # Rz(heading) Ry(pitch) as a quaternion, then axis-angle.
    ch, sh, cp, sp = math.cos(heading / 2), math.sin(heading / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    w, x, y, z = ch * cp, -sh * sp, ch * sp, sh * cp
    angle = 2 * math.acos(max(-1.0, min(1.0, w)))
    norm = math.sqrt(x * x + y * y + z * z)
    axis = (0.0, 0.0, 1.0) if norm == 0 else (x / norm, y / norm, z / norm)
    return [*axis, angle], direction


def look_at(camera, target):
    """(heading_deg, pitch_deg) of a camera at `camera` looking straight at `target`."""
    dx, dy, dz = (target[axis] - camera[axis] for axis in range(3))
    return math.degrees(math.atan2(dy, dx)), math.degrees(math.atan2(-dz, math.hypot(dx, dy)))


def field_of_view(camera, points, settings):
    """Viewing angle that shows every point (plus the margin) around their middle."""
    centre = middle(points)
    distance = max(math.dist(camera, centre), 1e-6)
    spread = max(math.dist(point, centre) for point in points) + settings["frame_margin_m"]
    angle = 2 * math.atan(spread / distance)
    return min(max(angle, settings["min_field_of_view_rad"]), settings["max_field_of_view_rad"])


def middle(points):
    return [sum(point[axis] for point in points) / len(points) for axis in range(3)]


def choose_camera_position(boxes, look_points, settings):
    """The place on the camera ring that sees the most of look_points past the buildings.

    The ring is centred on the middle of look_points (horizontally). Ties go to the
    first place tried (east, then counter-clockwise).
    """
    centre = middle(look_points)
    radius, height, count = settings["ring_radius_m"], settings["ring_height_m"], settings["ring_candidates"]
    best, best_seen = None, -1
    for k in range(count):
        angle = 2 * math.pi * k / count
        camera = (centre[0] + radius * math.cos(angle), centre[1] + radius * math.sin(angle), height)
        seen = sum(not any(segment_hits_box(camera, point, box) for box in boxes) for point in look_points)
        if seen > best_seen:
            best, best_seen = camera, seen
    return list(best)


def with_video(supervisor, job, nodes, recorder, folder, boxes=(), look_points=()):
    """The recorder itself, or, if the job has a "video" section, a VideoShooter around it
    saving frames in <folder>/frames and filming `nodes`.

    boxes, look_points: used to choose the place of a "fixed" camera when the job gives none.
    """
    if "video" not in job:
        return recorder
    settings = {**default_video_settings(), **job["video"]}
    if settings["camera"] == "fixed" and "camera_position" not in settings:
        settings["camera_position"] = choose_camera_position(boxes, look_points, settings)
    return VideoShooter(supervisor, nodes, recorder, folder / "frames", settings)


def find_viewpoint(supervisor):
    """The Viewpoint node (the 3D view's camera) of the world."""
    children = supervisor.getRoot().getField("children")
    for index in range(children.getCount()):
        node = children.getMFNode(index)
        if node.getTypeName() == "Viewpoint":
            return node
    raise RuntimeError("world has no Viewpoint node")


class VideoShooter:
    """Wraps another per-step object (a recorder): same job, plus frames.

    close() and summary() are passed on to the wrapped recorder. The settings used
    (including a chosen camera position) are saved as <frames>/video_settings.json.
    """

    def __init__(self, supervisor, nodes, inner_stepper, frames_folder, settings):
        if settings["camera"] not in ("chase", "fixed"):
            raise ValueError(f"unknown camera mode {settings['camera']!r}")
        self.supervisor = supervisor
        self.nodes = nodes
        self.inner = inner_stepper
        self.frames_folder = frames_folder
        self.settings = settings
        frames_folder.mkdir(parents=True, exist_ok=True)
        (frames_folder / "video_settings.json").write_text(json.dumps(settings, indent=1))
        viewpoint = find_viewpoint(supervisor)
        self.position = viewpoint.getField("position")
        self.orientation = viewpoint.getField("orientation")
        self.field_of_view = viewpoint.getField("fieldOfView")
        if settings["camera"] == "chase":
            orientation, direction = view_rotation(settings["view_heading_deg"], settings["view_pitch_deg"])
            self.orientation.setSFRotation(orientation)
            # camera position = middle of the nodes + offset
            self.offset = [-settings["camera_distance_m"] * component for component in direction]
        else:
            self.position.setSFVec3f(list(settings["camera_position"]))
        self.calls = 0

    def aim(self):
        points = [node.getPosition() for node in self.nodes]
        centre = middle(points)
        if self.settings["camera"] == "chase":
            self.position.setSFVec3f([centre[axis] + self.offset[axis] for axis in range(3)])
            return
        camera = self.settings["camera_position"]
        self.orientation.setSFRotation(view_rotation(*look_at(camera, centre))[0])
        self.field_of_view.setSFFloat(field_of_view(camera, points, self.settings))

    def step(self, simulation):
        finished = self.inner.step(simulation)
        self.aim()
        frame, remainder = divmod(self.calls, self.settings["steps_per_frame"])
        if remainder == 0:
            self.supervisor.exportImage(str(self.frames_folder / f"frame_{frame:05d}.jpg"), self.settings["jpeg_quality"])
        self.calls += 1
        return finished

    def close(self):
        self.inner.close()

    def summary(self):
        return self.inner.summary()
