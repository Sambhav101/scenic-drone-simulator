"""Street-grid city for the moving-target tracking study (Scenic 3.1): every scene family in one layout.

A 160 m x 160 m city of 3 x 3 blocks separated by streets (drone/city_grid.py). Each block is a
high-rise (22-45 m, closed rows), mid-rise (10-22 m) or low-rise (3-7 m, open) district, drawn per
block; about 60% of the blocks also have a 3-6 m alley through the middle; the share of each differs from city to city, so one scenario yields dense downtowns, quiet
low-rise quarters and mixtures. Street widths (3.5-10 m) are drawn per street. One building per lot,
36 in all, all axis-aligned.

The drone starts on a street centre line (or the ring road), 3 m or more from every building. The
target's walk is built in Python from the scene (drone/walk.py), in the style given by the
parameter `walkStyle` (mixed, uturn, zigzag or curved: the walk families of the study).

Inside Webots it is run by drone/controllers/scenic_supervisor (job mode "tracking").
Sample without Webots:  scenic tracking_city_grid.scenic --2d
"""

model scenic.simulators.webots.model

from scenic.core.distributions import distributionFunction

from drone.step_hook import StepHook
from drone.city_lib import Building, Drone, groundRegion
from drone.city_grid import (BUILDINGS, BLOCKS, NUMBERS_PER_ALLEY, NUMBERS_PER_BUILDING, CITY_SIZE_M, city_plan,
                             street_point, summary)
from drone.geometry import point_to_box_distance
from drone.scene_io import object_to_box

param layout = 'grid'
param droneController = 'follow_controller'
# DESIGN CHOICE (report): walking speed 0.8 to 1.8 m/s, as in every earlier scene family.
param walkSpeed = Range(0.8, 1.8)
param walkSeed = DiscreteRange(0, 2**31 - 1)
# Which of the walk families the target follows (a job can fix it to balance a batch).
param walkStyle = Uniform('mixed', 'uturn', 'zigzag', 'curved')
param stepCallback = None

workspace = Workspace(groundRegion(CITY_SIZE_M))

plan_of = distributionFunction(city_plan)
street_point_of = distributionFunction(street_point)
summary_of = distributionFunction(summary)

streetWidthsX = [Range(0, 1) for _ in range(BLOCKS - 1)]
streetWidthsY = [Range(0, 1) for _ in range(BLOCKS - 1)]
# Shares of high- and low-rise blocks in this city (three uniform draws, normalised): from nearly all of one
# district type to an even mixture.
rawHigh, rawLow, rawMid = Range(0, 1), Range(0, 1), Range(0, 1)
shareHigh = rawHigh / (rawHigh + rawLow + rawMid)
shareLow = rawLow / (rawHigh + rawLow + rawMid)
blockDraws = [Range(0, 1) for _ in range(BLOCKS * BLOCKS)]
buildingDraws = [Range(0, 1) for _ in range(BUILDINGS * NUMBERS_PER_BUILDING)]
alleyDraws = [Range(0, 1) for _ in range(BLOCKS * BLOCKS * NUMBERS_PER_ALLEY)]
plan = plan_of(streetWidthsX, streetWidthsY, shareHigh, shareLow, blockDraws, buildingDraws, alleyDraws)
param cityLayout = summary_of(plan)

buildings = []
for i in range(BUILDINGS):
    b = plan['buildings'][i]
    buildings.append(new Building at (b[0], b[1], b[4] / 2), facing (0, 0, 0),
                     with width b[2], with length b[3], with height b[4])

start = street_point_of(plan, Range(0, 1), Range(0, 1), Range(0, 1))
ego = new Drone at (start[0], start[1], 1 / 10), facing (Range(0, 360) deg, 0, 0),
    with controller globalParameters.droneController,
    with customData '{}'

# DESIGN CHOICE: the drone starts at least 3 m (horizontally) from every building, as in every study scene.
require all(point_to_box_distance((ego.position.x, ego.position.y, b.position.z), object_to_box('b', b)) >= 3
            for b in buildings)

stepCallback = globalParameters.stepCallback
require monitor StepHook(stepCallback)
