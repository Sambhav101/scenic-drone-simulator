"""Follow controller for the Mavic 2 Pro: follow a walking person between buildings (baseline).

Each step: read the drone's own sensors and the supervisor's message (the
person's position, only while visible), ask the planner (drone/follow_planner.py)
for a target point, and fly toward it with the shared position hold
(drone/flight_core.py). The building map is read once from
<run_dir>/controller_input.json; the controller's log goes to <run_dir>/controller.csv.
"""

import pathlib
import sys

from controller import Robot

# this file: <root>/drone/controllers/follow_controller/follow_controller.py
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[3]))
from drone import tracking_message  # noqa: E402
from drone.flight_core import PositionHold, default_control_config, setup_devices  # noqa: E402
from drone.follow_planner import FollowPlanner  # noqa: E402
from drone.scene_io import read_json  # noqa: E402


LOG_COLUMNS = ["controller_time", "sent", "walk_time", "seen", "mode", "goal_x", "goal_y",
               "waypoint_x", "waypoint_y", "target_altitude", "x", "y", "z", "braking"]


def main():
    robot = Robot()
    time_step = int(robot.getBasicTimeStep())
    config = default_control_config()
    # DESIGN CHOICE (report): straighten the flight path by making the roll push as strong as
    # the pitch push (roll gain 50 vs pitch gain 30). Tested in the empty world only.
    config["roll_push_scale"] = 50 / 30
    hold = PositionHold(setup_devices(robot, time_step), config, time_step / 1000)
    planner, log = None, None

    while robot.step(time_step) != -1:
        sensors = hold.read()
        message = tracking_message.decode(robot.getCustomData())
        if sensors is None or message is None:
            continue    # no GPS reading yet, or no message yet: motors stay idle on the ground
        if planner is None:
            run_dir = pathlib.Path(message["run_dir"])
            given = read_json(run_dir / "controller_input.json")
            config.update(given.get("control", {}))
            planner = FollowPlanner(given["buildings"], given["follow_settings"])
            # Line buffering: Webots ends this process without warning when the world reloads.
            log = open(run_dir / "controller.csv", "w", buffering=1)
            log.write(",".join(LOG_COLUMNS) + "\n")
        now = robot.getTime()
        x, y, altitude = planner.update(now, sensors["position"], message, sensors["velocity"])
        hold.fly_towards(sensors, x, y, altitude)
        goal = planner.goal or ("", "")    # no goal while climbing or waiting
        position = sensors["position"]
        row = (f"{now:.3f}", message["sent"], message["t"], int(message["seen"]), planner.mode, goal[0], goal[1],
               f"{x:.4f}", f"{y:.4f}", f"{altitude:.2f}", *(f"{value:.4f}" for value in position), planner.braking)
        log.write(",".join(str(value) for value in row) + "\n")


main()
