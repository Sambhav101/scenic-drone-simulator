"""Test controller for the drone: reads its per-step message and logs what it received.

It does not fly. It exists to check that the supervisor can hand the drone's
controller a fresh message (the person's position, only when visible) every
simulation step through the robot's customData field, and how late it arrives.
The message format is defined in drone/tracking_message.py; the log goes to
<run_dir>/controller.csv.
"""

import pathlib
import sys

from controller import Robot

# this file: <root>/drone/controllers/tracking_probe/tracking_probe.py
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[3]))
from drone import tracking_message  # noqa: E402


def main():
    robot = Robot()
    time_step = int(robot.getBasicTimeStep())
    log = None
    while robot.step(time_step) != -1:
        message = tracking_message.decode(robot.getCustomData())
        if message is None:
            continue
        if log is None:
            # Line buffering: Webots ends this process without warning when the world reloads.
            log = open(pathlib.Path(message["run_dir"]) / "controller.csv", "w", buffering=1)
            log.write("controller_time,sent,walk_time,seen,person_x,person_y\n")
        person = message["p"] or ["", ""]
        log.write(f"{robot.getTime():.3f},{message['sent']},{message['t']},{int(message['seen'])},"
                  f"{person[0]},{person[1]}\n")


main()
