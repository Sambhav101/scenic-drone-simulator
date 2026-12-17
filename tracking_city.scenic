"""City block for the person-following study (Scenic 3.1).

Each sample gives: box buildings, a drone start point on the ground, and the
walk's speed and seed. The walk itself is built in Python from these
(drone/walk.py), because it must respect rules that are awkward to express as
Scenic requirements (clearance along every leg, and so on).

Two layouts, chosen by the parameter `layout` (one scenario, one baseline):
    "city"  numBuildings random buildings; a random walk that must make an ideal
            follower lose sight at least once (walk route "random").
    "road"  two parallel buildings with a 4-7 m road between them, plus
            otherBuildings random ones kept away; the walk goes through the road and
            tightly round the corners of one of the two (walk route "alley"). The
            first two Building objects are the road's sides: the walk takes boxes[0]
            and boxes[1].
Each layout makes its random draws in the same order as the separate scenario
files it replaces, so the scenes flown before the merge are sampled again exactly
(checked: tests/test_scenarios.py).

Inside Webots it is run by drone/controllers/scenic_supervisor (job mode
"tracking"). Sample without Webots:  scenic tracking_city.scenic --2d
"""

model scenic.simulators.webots.model

from drone.step_hook import StepHook
from drone.city_lib import Building, Drone, groundRegion, buildingRegion
from drone.geometry import point_to_box_distance
from drone.scene_io import object_to_box

param layout = 'city'
if globalParameters.layout == 'road':
    # Buildings besides the two that form the road.
    param otherBuildings = 2
else:
    # DESIGN CHOICE: the number of buildings is a parameter, so clutter can be
    # varied and searched over later.
    param numBuildings = 6
    # Scene family "low buildings": how many of them are 3-7 m tall instead of 10-40 m (default none).
    param lowBuildings = 0
param blockSize = 100
# Which Webots controller runs on the drone.
param droneController = 'follow_controller'
if globalParameters.layout == 'road':
    # DESIGN CHOICE: a 4-7 m road: wide enough for the drone (1.5 m margin each side
    # leaves 1-4 m), narrow enough that the walls hide the person from most angles.
    param roadWidth = Range(4, 7)
# DESIGN CHOICE (report): walking speed 0.8 to 1.8 m/s.
param walkSpeed = Range(0.8, 1.8)
# Seed of the walk generator; a Scenic parameter so a search can vary it.
param walkSeed = DiscreteRange(0, 2**31 - 1)
# Set by the supervisor: a Python function called every simulation step.
param stepCallback = None

blockSize = globalParameters.blockSize
workspace = Workspace(groundRegion(blockSize))
buildingArea = buildingRegion(blockSize)

if globalParameters.layout == 'road':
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
    buildings = [first, second]
    for i in range(globalParameters.otherBuildings):
        other = new Building on buildingArea, facing (Range(0, 360) deg, 0, 0)
        # Scenic captures `other` as it is now (checked by sampling: tests/test_scenarios.py)
        require (distance from other to first) >= 32
        require (distance from other to second) >= 32
        buildings.append(other)
    # The drone starts behind the first building, on the road's centre line (in the first
    # building's frame: x = road centre, y = 16-20 m behind its near end).
    ego = new Drone at (first.position offset along roadHeading by
                        ((first.width + globalParameters.roadWidth) / 2, -(first.length / 2 + Range(16, 20)),
                         -first.height / 2 + 1 / 10)),    # resting on the ground (drone box 1/5 m tall)
        facing (roadHeading, 0, 0),
        with controller globalParameters.droneController,
        with customData '{}'
else:
    # Scenic rejects any sample where two objects overlap, so buildings never
    # intersect each other or the drone.
    buildings = []
    assert 0 <= globalParameters.lowBuildings <= globalParameters.numBuildings, "lowBuildings must be in 0..numBuildings"
    for i in range(globalParameters.numBuildings):
        if i < globalParameters.lowBuildings:
            # Scene family "low buildings": below the drone's 8 m follow height (the planner still
            # treats them as obstacles). Not drawn when lowBuildings = 0, so existing seeds are unchanged.
            buildings.append(new Building on buildingArea, facing (Range(0, 360) deg, 0, 0),
                             with height Range(3, 7))
        else:
            buildings.append(new Building on buildingArea, facing (Range(0, 360) deg, 0, 0))
    # DESIGN CHOICE: customData starts empty; the supervisor writes the drone's
    # per-step message into it (what the drone may know about the person).
    ego = new Drone on groundRegion(blockSize), facing (Range(0, 360) deg, 0, 0),
        with controller globalParameters.droneController,
        with customData '{}'

# DESIGN CHOICE: the drone starts at least 3 m (horizontally) from every building, so a
# wall right beside it cannot block the climb (take-off next to a wall was unreliable
# in earlier tests).
require all(point_to_box_distance((ego.position.x, ego.position.y, b.position.z), object_to_box('b', b)) >= 3
            for b in buildings)

stepCallback = globalParameters.stepCallback
require monitor StepHook(stepCallback)
