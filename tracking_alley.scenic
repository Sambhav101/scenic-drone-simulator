"""A narrow road between two buildings, for the person-following study (Scenic 3.1).

Two parallel box buildings stand side by side with a 4-7 m road between them;
a few more random buildings stand elsewhere in the block. The drone starts on
the ground 16-20 m behind the first building, in line with the road. The person's
walk (drone/walk.py, route "alley") goes through the road and then turns tightly
round the corners of one of the two buildings.

The first two Building objects must stay the road's two sides: the walk takes
boxes[0] and boxes[1]. Sample without Webots:  scenic tracking_alley.scenic --2d
"""

model scenic.simulators.webots.model

from drone.step_hook import StepHook
from drone.city_lib import Building, Drone, groundRegion, buildingRegion
from drone.geometry import point_to_box_distance
from drone.scene_io import object_to_box

# Buildings besides the two that form the road.
param otherBuildings = 2
param blockSize = 100
param droneController = 'follow_controller'
# DESIGN CHOICE: a 4-7 m road: wide enough for the drone (1.5 m margin each side
# leaves 1-4 m), narrow enough that the walls hide the person from most angles.
param roadWidth = Range(4, 7)
param walkSpeed = Range(0.8, 1.8)
param walkSeed = DiscreteRange(0, 2**31 - 1)
param stepCallback = None

blockSize = globalParameters.blockSize
workspace = Workspace(groundRegion(blockSize))
buildingArea = buildingRegion(blockSize)
roadHeading = Range(0, 360) deg

first = new Building on buildingArea, facing (roadHeading, 0, 0)
# The second building: to the right of the first (its local +x), gap = road width, same
# heading, standing on the ground (its centre height is its own half height).
secondWidth = Range(8, 16)
secondHeight = Range(10, 40)
second = new Building at (first.position offset along roadHeading by
                          (first.width / 2 + globalParameters.roadWidth + secondWidth / 2, 0,
                           secondHeight / 2 - first.height / 2)),
    facing (roadHeading, 0, 0), with width secondWidth, with height secondHeight

# DESIGN CHOICE: other buildings' centres stay 32 m from the road buildings' centres
# (two half-diagonals of the largest footprint, 2 x 11.3 m, plus room for the loop round
# a building), so the walk is not blocked and the road stays where sight is lost.
others = []
for i in range(globalParameters.otherBuildings):
    other = new Building on buildingArea, facing (Range(0, 360) deg, 0, 0)
    # Scenic captures `other` as it is now (checked by sampling: tests/test_scenarios.py)
    require (distance from other to first) >= 32
    require (distance from other to second) >= 32
    others.append(other)

# The drone starts behind the first building, on the road's centre line (in the first
# building's frame: x = road centre, y = 16-20 m behind its near end).
ego = new Drone at (first.position offset along roadHeading by
                    ((first.width + globalParameters.roadWidth) / 2, -(first.length / 2 + Range(16, 20)),
                     -first.height / 2 + 1 / 10)),    # resting on the ground (drone box 1/5 m tall)
    facing (roadHeading, 0, 0),
    with controller globalParameters.droneController,
    with customData '{}'

require all(point_to_box_distance((ego.position.x, ego.position.y, b.position.z), object_to_box('b', b)) >= 3
            for b in [first, second] + others)

stepCallback = globalParameters.stepCallback
require monitor StepHook(stepCallback)
