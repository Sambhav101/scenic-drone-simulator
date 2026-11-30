"""Checkpoint 3 test scene: three boxes and the drone, nothing else.

Small on purpose: every number can be compared by hand with what Webots
reports back (see drone/scene_check.py).
"""

model scenic.simulators.webots.model

from drone.step_hook import StepHook

# Set by the supervisor: a Python function called every simulation step.
param stepCallback = None
# DESIGN CHOICE: dropTest = True puts the drone 1 m above the roof of the
# first box with no controller, to test that the box is solid (the drone
# must land on the roof, not fall through it).
param dropTest = False

ground = RectangularRegion((0, 0, 0), 0, 60, 60)
workspace = Workspace(ground)


class TestBox(WebotsObject):
    """A box created in Webots by Scenic (webotsAdhoc), fixed in place."""
    webotsAdhoc: {'physics': False}
    shape: BoxShape()
    width: Range(4, 10)
    length: Range(4, 10)
    height: Range(5, 15)


class Drone(WebotsObject):
    """The Mavic 2 Pro already in the world; Scenic only moves it."""
    webotsName: 'MAVIC2PRO'
    shape: BoxShape()
    width: 1/2
    length: 1/2
    height: 1/5


boxes = []
for i in range(3):
    boxes.append(new TestBox on ground, facing (Range(0, 360) deg, 0, 0))

if globalParameters.dropTest:
    ego = new Drone at (0, 0, boxes[0].height / 2 + 1) relative to boxes[0]
else:
    ego = new Drone on ground, facing (Range(0, 360) deg, 0, 0)

# Read the parameter once here (when the file is compiled) and hand the
# function to the monitor.
stepCallback = globalParameters.stepCallback
require monitor StepHook(stepCallback)
