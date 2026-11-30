"""Per-step work during a tracking run: walk the person, compute visibility, message the drone, log.

The supervisor creates one TrackingRecorder per run; Scenic calls
recorder.step(...) once per simulation step (through the StepHook monitor).
Positions are the true ones from Webots, not what the drone believes.
The eye height and the ideal follower come from the walk settings, so the
walk generator and the log use the same definitions.
"""

import csv
import math

from drone import tracking_message
from drone.geometry import nearest_obstacle, touched_obstacle
from drone.visibility import ShadowSet, line_of_sight

# Pedestrian.proto's root is at hip height (its stock controller uses 1.27 m).
PERSON_ROOT_HEIGHT_M = 1.27
# DESIGN CHOICE (report): the walk, and the scoring, begin once the drone has finished its
# climb (the planner's climb_done_margin_m below the follow height) with the person in view.
# Until then the person stands at the walk's start. If that has not happened after 30 s
# the walk starts anyway and the run says so.
TAKEOFF_LIMIT_S = 30.0


def trace_columns():
    return [
        "sim_time",                       # s since the run began
        "webots_time",                    # Webots clock (the message's "sent" time)
        "walk_time",                      # s since the walk began (0 while the drone takes off)
        "walking",                        # 1 once the walk has begun: only these rows are scored
        "person_x", "person_y",           # where the person was put this step (the walk)
        "person_field_x", "person_field_y",   # the translation field read back right after setting it
        "person_node_x", "person_node_y",     # Webots' getPosition() of the person node
        "drone_x", "drone_y", "drone_z",
        "dist_nearest_building", "dist_horizontal_to_person",
        "drone_sees", "drone_margin",     # line of sight and visibility margin s from the real drone
        "follower_sees", "follower_margin",   # same for the ideal follower (geometry only)
        "message",                        # the text written into the drone's customData
        "nearest_building",               # name of the building dist_nearest_building is measured to
        "contact_points",                 # how many contact points Webots reports on the drone this step
        "touching_building",              # name of a building one of them lies on (empty if none)
    ]


class TrackingRecorder:
    """Walks the person, computes visibility, messages the drone and logs one row per step."""

    def __init__(self, supervisor, drone_node, person_node, boxes, walk, walk_settings, follow_settings,
                 trace_path, run_dir):
        self.supervisor = supervisor
        self.drone_node = drone_node
        self.person_node = person_node
        self.boxes = boxes
        self.walk = walk
        self.eye_height = walk_settings["eye_height_m"]
        self.follow_height = walk_settings["follow_height_m"]
        self.ready_height = follow_settings["follow_height_m"] - follow_settings["climb_done_margin_m"]
        self.follow_lag_s = walk_settings["follow_distance_m"] / walk.speed
        self.run_dir = run_dir
        self.walk_start = None
        self.takeoff_timed_out = False
        self.translation = person_node.getField("translation")
        self.rotation = person_node.getField("rotation")
        self.custom_data = drone_node.getField("customData")
        # Same contact rule as the delivery log (drone/geometry.py touched_obstacle).
        drone_node.enableContactPointsTracking(int(supervisor.getBasicTimeStep()), True)
        self.first_touch = None           # (walk time, building) of the first touch after the walk began
        self.touch_steps = 0
        self.trace_file = open(trace_path, "w", newline="")
        self.writer = csv.writer(self.trace_file)
        self.writer.writerow(trace_columns())
        self.start_time = supervisor.getTime()
        self.steps = 0
        self.last_time = 0.0

    def place_person(self, t):
        """Put the person where the walk says they are at time t; return (x, y)."""
        x, y = (float(value) for value in self.walk.position(t))
        self.translation.setSFVec3f([x, y, PERSON_ROOT_HEIGHT_M])
        self.rotation.setSFRotation([0, 0, 1, self.walk.heading(t)])
        return x, y

    def observe(self, eye, viewer, shadows):
        """(line of sight, visibility margin) from one viewer."""
        return line_of_sight(viewer, eye, self.boxes), shadows.margin(viewer)

    def walk_has_begun(self, now, drone):
        """Start the walk once the drone is up with the person in view (or after the take-off limit)."""
        if self.walk_start is None:
            start = self.walk.position(0.0)
            eye = (start[0], start[1], self.eye_height)
            ready = drone[2] >= self.ready_height and line_of_sight(drone, eye, self.boxes)
            if ready or now >= TAKEOFF_LIMIT_S:
                self.walk_start = now
                self.takeoff_timed_out = not ready
        return self.walk_start is not None

    def step(self, simulation):
        """Move, observe, message and log for one step. Returns True when the walk is over."""
        webots_time = self.supervisor.getTime()
        now = webots_time - self.start_time
        drone = self.drone_node.getPosition()
        walking = self.walk_has_begun(now, drone)
        t = now - self.walk_start if walking else 0.0
        node_position = self.person_node.getPosition()
        x, y = self.place_person(t)
        field = self.translation.getSFVec3f()

        eye = (x, y, self.eye_height)
        shadows = ShadowSet(eye, self.boxes)
        drone_sees, drone_margin = self.observe(eye, drone, shadows)
        follower = (*self.walk.position(t - self.follow_lag_s), self.follow_height)
        follower_sees, follower_margin = self.observe(eye, follower, shadows)
        message = tracking_message.encode(webots_time, t, drone_sees, (x, y), self.run_dir)
        building_distance, building_name = nearest_obstacle(drone, self.boxes)
        contacts = [contact.point for contact in self.drone_node.getContactPoints(True)]
        touching = touched_obstacle(contacts, self.boxes)
        if touching and walking:
            self.touch_steps += 1
            self.first_touch = self.first_touch or (round(t, 3), touching)
        self.custom_data.setSFString(message)

        self.writer.writerow([
            f"{now:.3f}", f"{webots_time:.3f}", f"{t:.3f}", int(walking),
            f"{x:.4f}", f"{y:.4f}", f"{field[0]:.4f}", f"{field[1]:.4f}",
            f"{node_position[0]:.4f}", f"{node_position[1]:.4f}",
            f"{drone[0]:.4f}", f"{drone[1]:.4f}", f"{drone[2]:.4f}",
            f"{building_distance:.4f}", f"{math.dist(drone[:2], (x, y)):.4f}",
            int(drone_sees), f"{drone_margin:.4f}", int(follower_sees), f"{follower_margin:.4f}",
            message, building_name, len(contacts), touching or "",
        ])
        self.steps += 1
        self.last_time = now
        return walking and t >= self.walk.duration

    def close(self):
        self.trace_file.close()

    def summary(self):
        return {"steps": self.steps, "sim_duration_s": self.last_time, "walk_duration_s": self.walk.duration,
                "walk_start_s": self.walk_start, "takeoff_timed_out": self.takeoff_timed_out,
                "first_touch_walk_time_s": self.first_touch[0] if self.first_touch else None,
                "first_touch_building": self.first_touch[1] if self.first_touch else None,
                "touch_steps": self.touch_steps}
