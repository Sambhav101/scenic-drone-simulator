"""Baseline delivery autopilot for the DJI Mavic 2 Pro (Webots).

Started from Webots' stock controller mavic2pro_patrol.py: the motor mixing
and the roll / pitch / altitude stabilisation are the stock ones, with the
stock constants. What is new is the route (climb, cruise, descend, hover)
and a position-hold law, because the stock controller can only fly past
waypoints at one fixed height and cannot stop over a point.

This controller is told ONE thing about the world: the goal point. It does
not know where the buildings are and does not avoid anything. (The message
may also name the route mode, "direct" or "flyover"; that is a setting of
the controller, not knowledge about the scene.) It is the
baseline whose failures are studied later. Route logic in plain words:
drone/AUTOPILOT.md.

Input (Webots "customData" field of the robot, JSON text):
    {"goal": [x, y, z]}                       required
    {"trace_file": "path.csv"}                optional: also write a GPS log
    {"stop_after_s": 120}                     optional: with trace_file, write
                                              "<trace_file>.done" at that time
    {"config": {"max_tilt_command": 5}}       optional: replace config values
                                              (used only for tuning tests)
For tuning tests the whole text can instead be given in the environment
variable DRONE_MISSION when launching Webots; it then replaces customData.
"""

import json
import math
import os
import pathlib
import sys

from controller import Robot

# this file: <root>/drone/controllers/delivery_autopilot/delivery_autopilot.py
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[3]))
from drone.flight_core import PositionHold, default_control_config, setup_devices  # noqa: E402


def default_config():
    """The route settings, plus the shared stabilisation and position-hold settings (drone/flight_core.py)."""
    return {
        **default_control_config(),
        # --- route ---
        # Two ways to pick the height of the level leg (see cruise_altitude()):
        #   "direct"  = goal height + direct_height_above_goal_m   (the baseline)
        #   "flyover" = the fixed height cruise_altitude_m         (kept for comparison)
        # DESIGN CHOICE (Sam's decision, DECISIONS.md): the baseline is "direct".
        # The fly-over route passed above every building, so it could not fail.
        "route_mode": "direct",
        # DESIGN CHOICE: direct route flies 3 m above the goal height. Enough to
        # come down onto the balcony from above; low enough that any building
        # on the straight line that is taller than the balcony is in the way.
        "direct_height_above_goal_m": 3.0,
        # DESIGN CHOICE: fly-over route cruises at 45 m, 5 m above the tallest
        # possible building (40 m).
        "cruise_altitude_m": 45.0,
        # DESIGN CHOICE (stock rule): the climb counts as finished 1 m below the cruise altitude.
        "climb_done_margin_m": 1.0,
        # DESIGN CHOICE: the cruise leg ends when the drone is within 1/2 m
        # (horizontally) of the point above the goal and slower than 1/2 m/s,
        # so it starts the descent from a near-standstill.
        "over_goal_radius_m": 0.5,
        "over_goal_speed_mps": 0.5,
        # DESIGN CHOICE: descend at full rate to 2 m above the goal height, then
        # lower the height setpoint slowly (1/4 m/s) for the last 2 m. The stock
        # altitude law overshoots when it arrives at full rate (measured, see
        # AUTOPILOT.md); the goal is only 1 m above the balcony slab.
        "final_approach_height_m": 2.0,
        "final_approach_start_margin_m": 0.5,
        "final_descent_rate_mps": 0.25,
    }


def read_mission(robot):
    """Parse the customData text. Returns a dict with at least "goal"."""
    text = os.environ.get("DRONE_MISSION") or robot.getCustomData()
    mission = json.loads(text)
    mission["goal"] = [float(value) for value in mission["goal"]]
    return mission


def cruise_altitude(goal, config):
    """Height of the level leg, from the route mode."""
    if config["route_mode"] == "direct":
        return goal[2] + config["direct_height_above_goal_m"]
    if config["route_mode"] == "flyover":
        return config["cruise_altitude_m"]
    raise ValueError(f"unknown route_mode {config['route_mode']!r}")


def choose_targets(state, position, speed_xy, goal, config, dt):
    """The route. Updates state["phase"] and returns (target_x, target_y, target_altitude).

    Phases, in order:
      climb    straight up over the start point to the cruise altitude
      cruise   level flight in a straight line to the point above the goal
      descend  straight down to 2 m above the goal height
      final    last 2 m down, slowly; then hold the goal point (hover)
    """
    x, y, z = position
    phase = state["phase"]
    cruise_height = cruise_altitude(goal, config)

    if phase == "climb":
        if z > cruise_height - config["climb_done_margin_m"]:
            phase = "cruise"
    elif phase == "cruise":
        distance_xy = math.hypot(goal[0] - x, goal[1] - y)
        if distance_xy < config["over_goal_radius_m"] and speed_xy < config["over_goal_speed_mps"]:
            phase = "descend"
    elif phase == "descend":
        approach_altitude = goal[2] + config["final_approach_height_m"]
        if z < approach_altitude + config["final_approach_start_margin_m"]:
            phase = "final"
            state["final_setpoint"] = approach_altitude
    state["phase"] = phase

    if phase == "climb":
        return state["start_x"], state["start_y"], cruise_height
    if phase == "cruise":
        return goal[0], goal[1], cruise_height
    if phase == "descend":
        return goal[0], goal[1], goal[2] + config["final_approach_height_m"]
    # final: lower the height setpoint a little every step until it reaches the goal height
    state["final_setpoint"] = max(goal[2], state["final_setpoint"] - config["final_descent_rate_mps"] * dt)
    return goal[0], goal[1], state["final_setpoint"]


def open_trace(mission, project_root):
    """Open the optional GPS log. Returns (file, path) or (None, None)."""
    if "trace_file" not in mission:
        return None, None
    path = pathlib.Path(mission["trace_file"])
    if not path.is_absolute():
        path = project_root / path
    path.parent.mkdir(parents=True, exist_ok=True)
    handle = open(path, "w")
    handle.write("sim_time,x,y,z,phase,target_x,target_y,target_altitude,dist_goal,roll,pitch,yaw\n")
    return handle, path


def main():
    robot = Robot()
    time_step = int(robot.getBasicTimeStep())
    dt = time_step / 1000
    config = default_config()
    mission = read_mission(robot)
    config.update(mission.get("config", {}))
    goal = mission["goal"]
    hold = PositionHold(setup_devices(robot, time_step), config, dt)
    # this file: <root>/drone/controllers/delivery_autopilot/delivery_autopilot.py
    project_root = pathlib.Path(__file__).resolve().parents[3]
    trace, trace_path = open_trace(mission, project_root)

    state = {"phase": "climb", "start_x": None, "start_y": None, "final_setpoint": None}
    start_time = None

    while robot.step(time_step) != -1:
        sensors = hold.read()
        if sensors is None:
            continue    # the GPS has no reading on the very first step
        position, velocity = sensors["position"], sensors["velocity"]
        roll, pitch, yaw = sensors["roll"], sensors["pitch"], sensors["yaw"]
        if state["start_x"] is None:
            state["start_x"], state["start_y"] = position[0], position[1]
            start_time = robot.getTime()

        speed_xy = math.hypot(velocity[0], velocity[1])
        target_x, target_y, target_altitude = choose_targets(state, position, speed_xy, goal, config, dt)
        hold.fly_towards(sensors, target_x, target_y, target_altitude)

        if trace is not None:
            elapsed = robot.getTime() - start_time
            dist_goal = math.dist(position, goal)
            trace.write(f"{elapsed:.3f},{position[0]:.4f},{position[1]:.4f},{position[2]:.4f},"
                        f"{state['phase']},{target_x:.4f},{target_y:.4f},{target_altitude:.4f},{dist_goal:.4f},"
                        f"{roll:.4f},{pitch:.4f},{yaw:.4f}\n")
            if "stop_after_s" in mission and elapsed >= mission["stop_after_s"]:
                trace.close()
                trace = None
                pathlib.Path(str(trace_path) + ".done").write_text("done\n")


main()
