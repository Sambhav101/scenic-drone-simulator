"""Random city block for the delivery-drone case study (Scenic 3.1).

Each sample gives: several box buildings, one balcony on the first
building, and a drone start point on the ground.

Sample without Webots:   scenic city_drone.scenic --2d   (top-down preview)
Change clutter:          scenic city_drone.scenic --param numBuildings 10
Inside Webots it is run by drone/controllers/scenic_supervisor.
"""

model scenic.simulators.webots.model

import json
from scenic.core.distributions import distributionFunction
from drone.step_hook import StepHook
from drone.city_lib import Building, Drone, groundRegion, buildingRegion

# DESIGN CHOICE: the number of buildings is a parameter, so later runs can
# sweep "clutter" the same way the vacuum study sweeps the number of toys.
param numBuildings = 6
# DESIGN CHOICE: block is 100 m x 100 m (was 70 m). At 70 m, 10 buildings of
# up to 16 m could not be placed (no scene in 20000 tries); at 100 m they
# need a few hundred tries. Cost: flights are longer.
param blockSize = 100
# DESIGN CHOICE: which Webots controller flies the drone is a parameter, so
# the scene can also be loaded with the drone switched off ('<none>').
param droneController = 'delivery_autopilot'
# DESIGN CHOICE: which route the autopilot flies is a parameter, passed on
# to the controller with the goal. 'direct' (the baseline) = level leg 3 m
# above the goal height; 'flyover' = level leg at 45 m, above every building.
param routeMode = 'direct'
# Set by the supervisor: a Python function called every simulation step
# (it writes the flight log). None when only sampling scenes.
param stepCallback = None

blockSize = globalParameters.blockSize
ground = groundRegion(blockSize)
workspace = Workspace(ground)
buildingArea = buildingRegion(blockSize)


class Balcony(WebotsObject):
    """A flat slab sticking out of a wall: the delivery target."""
    webotsAdhoc: {'physics': False}
    shape: BoxShape()
    width: 2        # how far it sticks out from the wall
    length: 3       # how wide it is along the wall
    height: 1/5     # slab thickness


@distributionFunction
def goalMessage(point, routeMode):
    """The text handed to the drone's controller: the goal point and the route mode, nothing else."""
    return json.dumps({'goal': [point.x, point.y, point.z], 'config': {'route_mode': routeMode}})


# --- buildings ---------------------------------------------------------
# Scenic rejects any sample where two objects overlap, so buildings never
# intersect each other.
buildings = []
for i in range(globalParameters.numBuildings):
    b = new Building on buildingArea, facing (Range(0, 360) deg, 0, 0)
    buildings.append(b)

deliveryBuilding = buildings[0]

# --- balcony -----------------------------------------------------------
# Height of the slab, as a fraction of the building height.
balconyFrac = Range(1/3, 4/5)
balconyZ = (balconyFrac - 1/2) * deliveryBuilding.height   # building-centre frame

# DESIGN CHOICE: 1 cm gap between slab and wall. Touching faces would count
# as an overlap and Scenic would reject every scene.
gap = 1/100
balcony = new Balcony at (deliveryBuilding.width / 2 + 1 + gap, 0, balconyZ) relative to deliveryBuilding,
    facing deliveryBuilding.orientation

# The point the drone must reach: 1 m above the middle of the slab.
# DESIGN CHOICE: 1 m above the slab and (because the slab is 2 m deep) 1 m
# out from the wall, so the goal itself respects the 1/2 m safety margin.
goal = new Point at (0, 0, 1) relative to balcony
# Saved with every sampled scene so the supervisor can write it to scene.json.
param goalPosition = goal.position

# --- drone start -------------------------------------------------------
# DESIGN CHOICE: the goal reaches the drone's controller through the Webots
# "customData" text field (Scenic's Webots interface copies this property
# into the field and then restarts the controller). The controller is told
# the goal point and its route mode only - not where the buildings are.
ego = new Drone on ground, facing (Range(0, 360) deg, 0, 0),
    with controller globalParameters.droneController,
    with customData goalMessage(goal.position, globalParameters.routeMode)

# DESIGN CHOICE: start at least 20 m (straight-line) from the balcony so
# every flight has to cross part of the block.
require (distance from ego to balcony) > 20

# Read the parameter once here (when the file is compiled) and hand the
# function to the monitor.
stepCallback = globalParameters.stepCallback
require monitor StepHook(stepCallback)
