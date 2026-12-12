"""Where should the following drone go? The planning layer of the follow controller (baseline).

Modes (report Figure 3, a hybrid automaton):
    climb      straight up over the start point to the follow height
    wait       up, but the person has not been seen yet: hold over the start point
    follow     the person is visible: aim for a point 6 m behind them
    reacquire  the person is hidden: fly to where they were last seen (baseline)
The drone knows the building boxes (the map) and its own position. It knows
the person's position only from messages that carry it, i.e. while visible.

Getting there: fly straight if the straight line keeps 1.5 m from every
building; otherwise follow the shortest path through points just outside the
building corners (a visibility graph). Everything is horizontal: at the
follow height every building (10-40 m) is taller than the drone.

Pure Python, no Webots: tested in tests/test_follow_planner.py.
"""

import collections
import heapq
import math

from drone.geometry import closest_point_on_box, footprint_corners, horizontal_clearance, horizontal_distance


def default_follow_settings():
    return {
        "follow_distance_m": 6.0,      # report: 6 m behind the person
        "follow_height_m": 8.0,        # report: follow height 8 m (baseline keeps it)
        "ceiling_m": 20.0,             # report: for the improved controller; unused by the baseline
        "building_margin_m": 1.5,      # report: target points and paths keep 1.5 m from buildings
        # DESIGN CHOICE: graph nodes sit 0.3 m further out than the margin, so a path
        # along a face keeps the margin even with rounding.
        "node_extra_m": 0.3,
        "candidate_count": 24,         # points tried on the circle around the person (every 15 degrees)
        "climb_done_margin_m": 0.5,    # climb ends 0.5 m below the follow height
        # DESIGN CHOICE: re-plan the path 10 times a second, not every 8 ms step;
        # the person moves at most 0.18 m in that time.
        "replan_period_s": 0.1,
        # The person's walking direction is estimated from their positions over the
        # last 0.5 s; slower than 0.2 m/s counts as standing (direction unknown).
        "heading_window_s": 0.5,
        "min_walking_speed_mps": 0.2,
        # --- improved controller: every setting below is off (None) by default, so the baseline is unchanged ---
        # Notes: filter_tau_s takes precedence over the slew settings; slew_window_s only acts while
        # reacquiring, where the visibility margin is 0, so slew_near_mps then always applies.
        # Setpoint slew: the setpoint sent to the position hold moves toward the planned
        # waypoint by at most this many m/s, so a 6 m jump at a mode switch is spread out.
        "slew_mps": None,
        # Setpoint low-pass filter (alternative to the slew, linear so reachability can model it
        # exactly): setpoint moves a fraction dt / tau of the way to the waypoint each step.
        "filter_tau_s": None,
        # If set, the slew acts only this many seconds after a Follow -> Reacquire switch (the
        # moment the setpoint jumps); at other times the setpoint is the waypoint itself.
        "slew_window_s": None,
        # Setpoint radius: the setpoint is never further than this from the drone (same direction).
        # The position hold's steady speed is about 0.68 x the setpoint distance (kp / kd), so a
        # radius R caps the speed near 0.68 R without a lagging setpoint.
        "setpoint_radius_m": None,
        # Guard-aware slew: the setpoint may move at slew_near_mps when the drone is about to lose
        # sight of the person (visibility margin s <= 0, hidden), rising linearly to slew_far_mps
        # when s >= slew_ramp_m. Overrides slew_mps when slew_near_mps is set.
        "slew_near_mps": None,
        "slew_far_mps": 3.3,
        "slew_ramp_m": 4.0,
        # Safe approach speed: the speed toward the nearest building may not exceed
        # sqrt(2 * a * (distance - safe margin)); above it, the setpoint is pushed away from the
        # building by brake_gain metres per m/s of excess, which makes the position hold brake.
        "brake_decel_mps2": None,
        "brake_margin_m": 1.0,
        "brake_gain": 3.0,
        # Reacquire goal: where the person would be if they kept walking at their last speed and
        # heading for the time they have been hidden (at most this many seconds); None = the
        # last-seen point (baseline).
        "predict_horizon_s": None,
        # Pursuit lead: in Follow the goal is moved on along the person's heading by speed x lead_s.
        # Holding speed v needs a standing setpoint error of (kd + drag/gain)/kp * v = 2.9 s * v
        # (reach/README.md, "Pursuit lead"; kd/kp alone is 1.5 s), so a lead near 3 s removes the
        # steady lag behind a walking target. None = no lead (baseline).
        "lead_s": None,
        # Corner advance: the drone follows the route through points just outside building corners and
        # the position hold brakes to a near stop at each one. If set, once the drone is this close to
        # the route's next point it aims at the point after it instead (when that leg keeps the margin),
        # so it cuts the corner rather than stopping at it. None = aim at each point in turn (baseline).
        # The leg to the point after it must keep advance_margin_m from the buildings (not the full 1.5 m:
        # route points sit just outside the corners, so at the full margin the cut is blocked in practice;
        # a first flight with the full margin was identical to the lead alone). The specification only needs 0.5 m.
        "advance_radius_m": None,
        "advance_margin_m": 1.0,
    }


def unit(dx, dy):
    length = math.hypot(dx, dy)
    return (0.0, 0.0) if length == 0 else (dx / length, dy / length)


class FollowPlanner:
    """Turns (time, own position, latest message) into a target point for the position hold."""

    def __init__(self, boxes, settings=None):
        self.boxes = boxes
        self.settings = settings or default_follow_settings()
        self.mode = "climb"
        self.start_xy = None
        self.sightings = collections.deque()   # recent (time, x, y) of the person
        self.last_seen = None
        self.heading = None            # unit vector of the person's walking direction
        self.speed = 0.0               # their walking speed (m/s), 0 until they have walked
        self.last_seen_t = None
        self.goal = None
        self.waypoint = None
        self.next_replan = -math.inf
        self.setpoint = None           # slewed setpoint (improved controller)
        self.last_t = None
        self.last_sent = None
        self.margin = 0.0              # visibility margin s at the last replan (0 while hidden)
        self.reacquire_since = None    # time of the latest Follow -> Reacquire switch
        self.braking = 0               # 1 while the safe-approach-speed rule is acting
        self.nodes = self.corner_nodes()
        self.edges = {i: [(j, math.dist(a, b)) for j, b in enumerate(self.nodes)
                          if i != j and self.clear(a, b)] for i, a in enumerate(self.nodes)}

    # ---- geometry helpers ----
    def free(self, point):
        return all(horizontal_distance(point, box) >= self.settings["building_margin_m"] for box in self.boxes)

    def clear(self, a, b, margin=None):
        margin = self.settings["building_margin_m"] if margin is None else margin
        return all(horizontal_clearance(a, b, box) >= margin for box in self.boxes)

    def nearest_free(self, point):
        """The point itself if free, else the closest free point on rings of 0.5-3 m around it."""
        if self.free(point):
            return point
        for radius in (0.5, 1.0, 1.5, 2.0, 2.5, 3.0):
            ring = [(point[0] + radius * math.cos(math.pi * k / 8), point[1] + radius * math.sin(math.pi * k / 8))
                    for k in range(16)]
            free = [candidate for candidate in ring if self.free(candidate)]
            if free:
                return min(free, key=lambda candidate: math.dist(candidate, point))
        return point

    def corner_nodes(self):
        """A point diagonally outside every building corner, kept only if it is free."""
        offset = self.settings["building_margin_m"] + self.settings["node_extra_m"]
        nodes = []
        for box in self.boxes:
            centre = box["centre"]
            corners = footprint_corners(box)
            for k, corner in enumerate(corners):
                # outward = away from the two neighbouring corners
                previous, following = corners[k - 1], corners[(k + 1) % 4]
                ax, ay = unit(corner[0] - following[0], corner[1] - following[1])
                bx, by = unit(corner[0] - previous[0], corner[1] - previous[1])
                point = (corner[0] + offset * (ax + bx), corner[1] + offset * (ay + by))
                if self.free(point):
                    nodes.append(point)
        return nodes

    # ---- choosing where to be ----
    def update_person(self, t, person_xy):
        """Remember a sighting and re-estimate the walking direction."""
        self.sightings.append((t, person_xy[0], person_xy[1]))
        window = self.settings["heading_window_s"]
        while len(self.sightings) > 2 and self.sightings[1][0] <= t - window:
            self.sightings.popleft()
        t0, x0, y0 = self.sightings[0]
        if t > t0:
            speed = math.hypot(person_xy[0] - x0, person_xy[1] - y0) / (t - t0)
            if speed >= self.settings["min_walking_speed_mps"]:
                self.heading = unit(person_xy[0] - x0, person_xy[1] - y0)
                self.speed = speed
            else:
                self.speed = 0.0       # standing: a hidden person is not expected to walk on
        self.last_seen = person_xy
        self.last_seen_t = t

    def expected_position(self, t):
        """Where the hidden person is expected to be: the last-seen point, moved on along their
        last heading at their last speed for the hidden time (at most predict_horizon_s)."""
        horizon = self.settings["predict_horizon_s"]
        if horizon is None or self.heading is None:
            return self.last_seen
        hidden = min(t - self.last_seen_t, horizon)
        return (self.last_seen[0] + self.heading[0] * self.speed * hidden,
                self.last_seen[1] + self.heading[1] * self.speed * hidden)

    def behind_point(self, person_xy, drone_xy):
        """The free point on the 6 m circle closest to straight behind the person.

        Before the person has walked, "behind" is the side the drone is on.
        """
        d = self.settings["follow_distance_m"]
        back = (-self.heading[0], -self.heading[1]) if self.heading else unit(
            drone_xy[0] - person_xy[0], drone_xy[1] - person_xy[1])
        ideal = (person_xy[0] + d * back[0], person_xy[1] + d * back[1])
        count = self.settings["candidate_count"]
        candidates = [(person_xy[0] + d * math.cos(2 * math.pi * k / count),
                       person_xy[1] + d * math.sin(2 * math.pi * k / count)) for k in range(count)]
        free = [point for point in [ideal] + candidates if self.free(point)]
        if not free:
            return self.nearest_free(ideal)
        return min(free, key=lambda point: math.dist(point, ideal))

    # ---- getting there ----
    def path(self, start, goal):
        """Shortest path start -> goal that keeps the margin; [start, goal] if straight is clear or no path exists.

        DESIGN CHOICE: if the drone has drifted inside the margin, legs leaving it only
        need to keep 90% of its current distance, otherwise no leg could leave at all.
        """
        if not self.nodes:
            return [start, goal]
        current = min((horizontal_distance(start, box) for box in self.boxes), default=math.inf)
        start_margin = min(self.settings["building_margin_m"], 0.9 * current)
        if self.clear(start, goal, start_margin):
            return [start, goal]
        start_edges = [(j, math.dist(start, node)) for j, node in enumerate(self.nodes)
                       if self.clear(start, node, start_margin)]
        goal_links = {j: math.dist(node, goal) for j, node in enumerate(self.nodes) if self.clear(node, goal)}
        best = {j: cost for j, cost in start_edges}
        previous = {j: None for j, _ in start_edges}
        queue = [(cost, j) for j, cost in start_edges]
        heapq.heapify(queue)
        finished = set()
        best_total, best_last = math.inf, None
        while queue:
            cost, i = heapq.heappop(queue)
            if i in finished or cost > best.get(i, math.inf):
                continue
            finished.add(i)
            if i in goal_links and cost + goal_links[i] < best_total:
                best_total, best_last = cost + goal_links[i], i
            for j, length in self.edges[i]:
                if cost + length < best.get(j, math.inf):
                    best[j], previous[j] = cost + length, i
                    heapq.heappush(queue, (cost + length, j))
        if best_last is None:
            return [start, goal]
        route, node = [], best_last
        while node is not None:
            route.append(self.nodes[node])
            node = previous[node]
        return [start] + route[::-1] + [goal]

    def next_waypoint(self, route, drone_xy):
        """route[1], or route[2] when the drone is within advance_radius_m of route[1] and the
        straight leg to route[2] keeps advance_margin_m (relaxed to 90% of the drone's current
        distance if it is already closer, as in path)."""
        radius = self.settings["advance_radius_m"]
        if radius is None or len(route) < 3 or math.dist(drone_xy, route[1]) > radius:
            return route[1]
        current = min((horizontal_distance(drone_xy, box) for box in self.boxes), default=math.inf)
        margin = min(self.settings["advance_margin_m"], 0.9 * current)
        return route[2] if self.clear(drone_xy, route[2], margin) else route[1]

    def visibility_margin(self, drone_xy, altitude):
        """The visibility margin s of the drone's position for the person at the last sighting."""
        from drone.visibility import ShadowSet   # only here: pulls in scipy, which the baseline does not need
        eye = (self.last_seen[0], self.last_seen[1], 1.0)       # eye point 1 m above the person's feet
        return ShadowSet(eye, self.boxes).margin((drone_xy[0], drone_xy[1], altitude))

    def seed_setpoint(self, drone_xy):
        """Start a slewed or filtered setpoint from the one last sent (the drone's position at first)."""
        if self.setpoint is None:
            self.setpoint = self.last_sent or drone_xy

    def slew_rate(self):
        settings = self.settings
        if settings["slew_near_mps"] is None:
            return settings["slew_mps"]
        fraction = min(max(self.margin / settings["slew_ramp_m"], 0.0), 1.0)
        return settings["slew_near_mps"] + (settings["slew_far_mps"] - settings["slew_near_mps"]) * fraction

    # ---- shaping the setpoint (improved controller) ----
    def slew_active(self, t):
        window = self.settings["slew_window_s"]
        return window is None or (self.reacquire_since is not None and t - self.reacquire_since <= window)

    def shape(self, t, drone_xy, velocity, waypoint):
        """The setpoint actually sent: the waypoint, slewed and kept from approaching a wall too fast."""
        settings = self.settings
        dt = 0.0 if self.last_t is None else t - self.last_t
        self.last_t = t
        target = waypoint
        if settings["filter_tau_s"] is not None:
            self.seed_setpoint(drone_xy)
            blend = min(dt / settings["filter_tau_s"], 1.0)
            self.setpoint = (self.setpoint[0] + (waypoint[0] - self.setpoint[0]) * blend,
                             self.setpoint[1] + (waypoint[1] - self.setpoint[1]) * blend)
            target = self.setpoint
        elif self.slew_rate() is not None and self.slew_active(t):
            self.seed_setpoint(drone_xy)
            step = self.slew_rate() * dt
            gap = math.dist(self.setpoint, waypoint)
            if gap <= step:
                self.setpoint = waypoint
            else:
                self.setpoint = (self.setpoint[0] + (waypoint[0] - self.setpoint[0]) * step / gap,
                                 self.setpoint[1] + (waypoint[1] - self.setpoint[1]) * step / gap)
            target = self.setpoint
        else:
            self.setpoint = None           # inactive: the next slew starts again from the drone
        radius = settings["setpoint_radius_m"]
        if radius is not None:
            reach = math.dist(target, drone_xy)
            if reach > radius:
                target = (drone_xy[0] + (target[0] - drone_xy[0]) * radius / reach,
                          drone_xy[1] + (target[1] - drone_xy[1]) * radius / reach)
        self.braking = 0
        if settings["brake_decel_mps2"] is not None and velocity is not None and self.boxes:
            nearest = min((closest_point_on_box((*drone_xy, 0.0), box) for box in self.boxes),
                          key=lambda c: math.hypot(c[0] - drone_xy[0], c[1] - drone_xy[1]))
            dx, dy = drone_xy[0] - nearest[0], drone_xy[1] - nearest[1]
            distance = math.hypot(dx, dy)
            if distance > 0:
                nx, ny = dx / distance, dy / distance                  # away from the building
                toward = -(velocity[0] * nx + velocity[1] * ny)
                room = max(distance - settings["brake_margin_m"], 0.0)
                allowed = math.sqrt(2 * settings["brake_decel_mps2"] * room)
                if toward > allowed:
                    push = settings["brake_gain"] * (toward - allowed)
                    rel_n = (target[0] - drone_xy[0]) * nx + (target[1] - drone_xy[1]) * ny
                    if rel_n < push:
                        target = (target[0] + (push - rel_n) * nx, target[1] + (push - rel_n) * ny)
                        self.braking = 1
        self.last_sent = target
        return target

    # ---- one control step ----
    def update(self, t, position, message, velocity=None):
        """Target (x, y, altitude) for this step. message: decoded tracking message or None.

        velocity: the drone's own horizontal velocity (vx, vy), used by the improved controller only."""
        settings = self.settings
        drone_xy = (position[0], position[1])
        if self.start_xy is None:
            self.start_xy = drone_xy
        seen = message is not None and message["seen"]
        if seen:
            self.update_person(t, tuple(message["p"]))
        if self.mode == "climb" and position[2] >= settings["follow_height_m"] - settings["climb_done_margin_m"]:
            self.mode = "wait"
        if self.mode == "climb" or self.last_seen is None:
            return self.start_xy[0], self.start_xy[1], settings["follow_height_m"]    # hold over the start
        previous_mode = self.mode
        self.mode = "follow" if seen else "reacquire"
        if self.mode == "reacquire" and previous_mode == "follow":
            self.reacquire_since = t
        if t >= self.next_replan or self.waypoint is None:
            if self.settings["slew_near_mps"] is not None:
                self.margin = self.visibility_margin(drone_xy, position[2]) if seen else 0.0
            if seen:
                self.goal = self.behind_point(self.last_seen, drone_xy)
                if settings["lead_s"] is not None and self.heading is not None:
                    self.goal = self.nearest_free((self.goal[0] + self.heading[0] * self.speed * settings["lead_s"],
                                                   self.goal[1] + self.heading[1] * self.speed * settings["lead_s"]))
            else:
                # The person walks 1-2 m from walls; the drone aims at the nearest point 1.5 m out.
                self.goal = self.nearest_free(self.expected_position(t))
            self.waypoint = self.next_waypoint(self.path(drone_xy, self.goal), drone_xy)
            self.next_replan = t + settings["replan_period_s"]
        target = self.shape(t, drone_xy, velocity, self.waypoint)
        return target[0], target[1], settings["follow_height_m"]
