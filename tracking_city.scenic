"""Random city block for the person-following study (Scenic 3.1).

Each sample gives: several box buildings, a drone start point on the ground,
and the walk's speed and seed. The walk itself is built in Python from these
(drone/walk.py), because it must respect rules that are awkward to express
as Scenic requirements (clearance along every leg, and that an ideal follower
loses sight at least once).

Inside Webots it is run by drone/controllers/scenic_supervisor (job mode
"tracking_probe"). Sample without Webots:  scenic tracking_city.scenic --2d
"""

model scenic.simulators.webots.model

from drone.step_hook import StepHook
from drone.city_lib import Building, Drone, groundRegion, buildingRegion
from drone.geometry import point_to_box_distance
from drone.scene_io import object_to_box

# DESIGN CHOICE: the number of buildings is a parameter, as for delivery, so
# clutter can be varied and searched over later.
param numBuildings = 6
param blockSize = 100
# Which Webots controller runs on the drone.
param droneController = 'follow_controller'
# DESIGN CHOICE (report): walking speed 0.8 to 1.8 m/s.
param walkSpeed = Range(0.8, 1.8)
# Seed of the walk generator; a Scenic parameter so a search can vary it.
param walkSeed = DiscreteRange(0, 2**31 - 1)
# Set by the supervisor: a Python function called every simulation step.
param stepCallback = None

blockSize = globalParameters.blockSize
workspace = Workspace(groundRegion(blockSize))
buildingArea = buildingRegion(blockSize)

# Scenic rejects any sample where two objects overlap, so buildings never
# intersect each other or the drone.
buildings = []
for i in range(globalParameters.numBuildings):
    buildings.append(new Building on buildingArea, facing (Range(0, 360) deg, 0, 0))

# DESIGN CHOICE: customData starts empty; the supervisor writes the drone's
# per-step message into it (what the drone may know about the person).
ego = new Drone on groundRegion(blockSize), facing (Range(0, 360) deg, 0, 0),
    with controller globalParameters.droneController,
    with customData '{}'

# DESIGN CHOICE: the drone starts at least 3 m (horizontally) from every building, so a
# wall right beside it cannot block the climb (the delivery study saw take-off trouble
# next to walls).
require all(point_to_box_distance((ego.position.x, ego.position.y, b.position.z), object_to_box('b', b)) >= 3
            for b in buildings)

stepCallback = globalParameters.stepCallback
require monitor StepHook(stepCallback)
