"""Per-step flight log: one CSV row every simulation step, plus an end-of-flight summary.

The supervisor creates one FlightRecorder per flight and Scenic calls
recorder.step(...) once per simulation step (through the StepHook monitor).
The recorder reads the drone's true position from Webots, so the log does
not depend on what the drone's own controller believes.
"""

import collections
import csv
import math

from drone.geometry import distance_between_points, nearest_obstacle


def trace_columns():
    return [
        "sim_time",                # seconds since the flight started
        "x", "y", "z",             # drone centre, metres, world frame
        "dist_nearest_obstacle",   # centre-to-surface distance, min over all buildings and the balcony slab
        "nearest_obstacle",        # name of that obstacle (as in scene.json)
        "dist_goal",               # centre-to-goal-point distance
        "contact_points",          # how many contact points Webots reports on the drone this step
        "touching_obstacle",       # 1 if one of those contact points lies on an obstacle
    ]


def default_flight_limits():
    """Thresholds that decide when a flight has arrived, crashed or run out of time."""
    return {
        # Approved decision (DECISIONS.md): arrived = centre within 1 m of the goal point.
        "arrival_radius_m": 1.0,
        # DESIGN CHOICE: keep simulating 15 s after the first arrival. The drone
        # enters the 1 m arrival radius while still sinking slowly toward the
        # goal; with only 5 s the log stopped before it had settled (first test
        # flights), so the closest approach to the slab and wall was cut off.
        "hover_after_arrival_s": 15.0,
        # A touch does NOT end the flight by itself: the drone may clip a wall,
        # recover and still deliver, and that must be recorded as it happened.
        # After a touch the flight ends as "crashed" when the drone is clearly
        # not going anywhere any more:
        # DESIGN CHOICE: "stuck" = it has moved less than 1/4 m in the last 5 s
        # (lying on a roof or the ground, or pushing against a wall).
        "stuck_window_s": 5.0,
        "stuck_distance_m": 0.25,
        # DESIGN CHOICE: "grounded" = it has been below 1 m height for 10 s in a
        # row (fell to the ground and is thrashing about instead of lying still).
        # A drone that falls, lands upright and takes off again clears 1 m in
        # about 3 s, so it is not stopped by this rule.
        "grounded_height_m": 1.0,
        "grounded_time_s": 10.0,
        # DESIGN CHOICE: a contact point counts as "on an obstacle" if it is
        # within 5 cm of that obstacle's box. Contact points on the ground
        # (take-off) are farther than that from any building, so they do not count.
        "contact_tolerance_m": 0.05,
        # DESIGN CHOICE: second, distance-only crash test for comparison:
        # centre closer than 1/6 m (half of the 1/3 m airframe) to an obstacle.
        "airframe_radius_m": 1 / 6,
        # DESIGN CHOICE: per-flight limit in simulated seconds (see drone/AUTOPILOT.md
        # for how it was picked from measured flight times).
        "time_limit_s": 240.0,
    }


class FlightRecorder:
    """Logs one flight and decides when it is over."""

    def __init__(self, supervisor, drone_node, obstacles, goal, limits, trace_path):
        self.supervisor = supervisor
        self.drone_node = drone_node
        self.obstacles = obstacles
        self.goal = goal
        self.limits = limits

        self.trace_file = open(trace_path, "w", newline="")
        self.writer = csv.writer(self.trace_file)
        self.writer.writerow(trace_columns())

        # Ask Webots to report contact points of the drone and all its parts, every step.
        step_ms = int(supervisor.getBasicTimeStep())
        drone_node.enableContactPointsTracking(step_ms, True)

        self.start_time = supervisor.getTime()
        self.steps = 0
        self.last_time = 0.0
        self.min_dist_obstacle = math.inf
        self.min_dist_obstacle_time = None
        self.min_dist_obstacle_name = "none"
        self.min_dist_goal = math.inf
        self.arrival_time = None
        self.touch_time = None
        self.touched_obstacle_name = None
        self.touch_steps = 0
        self.down_rule = None
        self.end_reason = None
        # (time, position) of the last few seconds, for the "stuck" rule
        self.recent_positions = collections.deque()
        # time since which the drone has been below the "grounded" height (None = it is above)
        self.low_since = None

    def contact_on_obstacle(self, contact_points):
        """Return the name of an obstacle one of the contact points lies on, or None."""
        for contact in contact_points:
            distance, name = nearest_obstacle(contact.point, self.obstacles)
            if distance <= self.limits["contact_tolerance_m"]:
                return name
        return None

    def step(self, simulation):
        """Log one row. Returns True when the flight should end."""
        sim_time = self.supervisor.getTime() - self.start_time
        position = self.drone_node.getPosition()
        dist_obstacle, obstacle_name = nearest_obstacle(position, self.obstacles)
        dist_goal = distance_between_points(position, self.goal)
        contact_points = self.drone_node.getContactPoints(True)
        touched_name = self.contact_on_obstacle(contact_points)

        self.writer.writerow([
            f"{sim_time:.3f}",
            f"{position[0]:.4f}", f"{position[1]:.4f}", f"{position[2]:.4f}",
            f"{dist_obstacle:.4f}", obstacle_name, f"{dist_goal:.4f}",
            len(contact_points), 1 if touched_name else 0,
        ])

        self.steps += 1
        self.last_time = sim_time
        if dist_obstacle < self.min_dist_obstacle:
            self.min_dist_obstacle = dist_obstacle
            self.min_dist_obstacle_time = sim_time
            self.min_dist_obstacle_name = obstacle_name
        self.min_dist_goal = min(self.min_dist_goal, dist_goal)
        if self.arrival_time is None and dist_goal <= self.limits["arrival_radius_m"]:
            self.arrival_time = sim_time
        if touched_name:
            self.touch_steps += 1
            if self.touch_time is None:
                self.touch_time = sim_time
                self.touched_obstacle_name = touched_name

        self.remember_position(sim_time, position)
        self.end_reason = self.reason_to_stop(sim_time)
        return self.end_reason is not None

    def remember_position(self, sim_time, position):
        """Keep what the "stuck" and "grounded" rules need."""
        self.recent_positions.append((sim_time, position))
        # keep one entry that is at least stuck_window_s old, drop anything older
        window = self.limits["stuck_window_s"]
        while len(self.recent_positions) > 1 and self.recent_positions[1][0] <= sim_time - window:
            self.recent_positions.popleft()
        if position[2] < self.limits["grounded_height_m"]:
            if self.low_since is None:
                self.low_since = sim_time
        else:
            self.low_since = None

    def down_after_touch(self, sim_time):
        """After a touch: which rule says the drone is down ("stuck" / "grounded"), or None."""
        limits = self.limits
        since_touch = sim_time - self.touch_time
        old_time, old_position = self.recent_positions[0]
        newest_position = self.recent_positions[-1][1]
        window_is_full = sim_time - old_time >= limits["stuck_window_s"]
        if (since_touch >= limits["stuck_window_s"] and window_is_full
                and distance_between_points(old_position, newest_position) < limits["stuck_distance_m"]):
            return "stuck"
        if self.low_since is not None:
            low_for = sim_time - max(self.low_since, self.touch_time)
            if low_for >= limits["grounded_time_s"]:
                return "grounded"
        return None

    def reason_to_stop(self, sim_time):
        """Why the flight ends now, or None to keep flying.

        "arrived"     reached the goal and the hover window after it is over
                      (also when it touched something on the way)
        "crashed"     touched an obstacle, did not arrive, and is now stuck or grounded
        "time_limit"  neither of the above within the time limit
        """
        limits = self.limits
        if self.arrival_time is not None:
            if sim_time >= self.arrival_time + limits["hover_after_arrival_s"]:
                return "arrived"
        elif self.touch_time is not None:
            self.down_rule = self.down_after_touch(sim_time)
            if self.down_rule is not None:
                return "crashed"
        if sim_time >= limits["time_limit_s"]:
            return "time_limit"
        return None

    def close(self):
        self.trace_file.close()

    def summary(self):
        """End-of-flight facts, straight from what was logged."""
        return {
            "arrived": self.arrival_time is not None,
            "arrival_time_s": self.arrival_time,
            # "touched" = Webots reported, at any time, a contact point of the drone lying on an obstacle.
            "touched": self.touch_time is not None,
            # "crashed" = it touched, did not arrive, and ended up stuck or grounded.
            "crashed": self.end_reason == "crashed",
            "crash_rule": self.down_rule,
            "touch_time_s": self.touch_time,
            "touched_obstacle": self.touched_obstacle_name,
            "touch_steps": self.touch_steps,
            "min_dist_obstacle_m": self.min_dist_obstacle,
            "min_dist_obstacle_time_s": self.min_dist_obstacle_time,
            "min_dist_obstacle_name": self.min_dist_obstacle_name,
            "within_airframe_radius": self.min_dist_obstacle <= self.limits["airframe_radius_m"],
            "min_dist_goal_m": self.min_dist_goal,
            "sim_duration_s": self.last_time,
            "steps": self.steps,
            "end_reason": self.end_reason if self.end_reason else "simulation_stopped_early",
        }
