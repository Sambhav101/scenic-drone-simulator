"""The building and drone classes and regions of the city block (used by tracking_city.scenic).

Only class and region definitions live here. Each scenario creates its own
objects, in its own order, so moving these definitions here does not change
which scene a seed produces (checked against the saved delivery scenes).
"""

model scenic.simulators.webots.model

# DESIGN CHOICE: building centres are sampled 14 m inside the block edge.
# 14 m = half the diagonal of the largest footprint (16 m x 16 m -> about
# 11 1/3 m) plus the 2 m balcony, rounded up. This way a building or its
# balcony can never stick out of the block. Before, centres were sampled
# over the whole block and about half of all buildings poked over the edge,
# which threw the whole scene away - the main reason sampling was so slow.
edgeMargin = 14


def groundRegion(blockSize):
    """The whole block, at ground level."""
    return RectangularRegion((0, 0, 0), 0, blockSize, blockSize)


def buildingRegion(blockSize):
    """Where building centres may be placed."""
    return RectangularRegion((0, 0, 0), 0, blockSize - 2 * edgeMargin, blockSize - 2 * edgeMargin)


class Building(WebotsObject):
    """A box building. Scenic creates it in Webots (webotsAdhoc)."""
    # DESIGN CHOICE: no physics = the building is a fixed obstacle that can
    # be hit but never moves or falls over.
    webotsAdhoc: {'physics': False}
    shape: BoxShape()
    width: Range(8, 16)
    length: Range(8, 16)
    height: Range(10, 40)


class Drone(WebotsObject):
    """The Mavic 2 Pro already in the world; Scenic only moves it."""
    webotsName: 'MAVIC2PRO'
    shape: BoxShape()
    # DESIGN CHOICE: a box a bit larger than the real airframe (about
    # 1/3 m across), so the start point has room for the propellers.
    width: 1/2
    length: 1/2
    height: 1/5
